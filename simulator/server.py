"""HTTP server that runs the banquet demo loop and streams it to the web console.

Purpose:  Run ``tools.demo.run_demo.DemoLoop`` (real pointing and control
          code, automatic mode switching) in real time or faster on a
          background thread and expose it to the browser console in
          ``simulator/web``.
Inputs:   Console commands: run/pause, scenario (restarts the run there), speed.
Outputs:  A JSON config, a Server-Sent Events stream of state frames, CSV
          export, and the built console's static files.
Status:   ground tooling; standard library only.

Routes:
    GET  /api/config       static description of the run
    GET  /api/stream       Server-Sent Events, one JSON frame per event
    POST /api/command      {"cmd": name, "value": optional}: play, pause,
                           scenario (normal | detumble | operational), reset, speed (10 | 50 | 100 | 250)
    GET  /api/export.csv   the in-memory log
    GET  /api/health       {"ok": true}
    GET  /*                the built console from ``simulator/web/dist``

The server binds to localhost by default and refuses commands whose Origin is
another site, so a web page elsewhere cannot drive it.
"""
from __future__ import annotations

import csv
import io
import json
import mimetypes
import threading
import time
from collections import deque
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional, TextIO
from urllib.parse import urlparse

import numpy as np

from cloversat.geometry.geometry_constants import OMEGA_EARTH, R_EARTH
from cloversat.geometry.quaternion import rotate_vector, to_rotation_matrix
from cloversat.datatypes.command_types import Mode
from tools.demo.run_demo import DT_S, PRESETS, DemoLoop, Frame, mode_label

WEB_DIST = Path(__file__).resolve().parent / "web" / "dist"
SPEEDS = (10.0, 50.0, 100.0, 250.0, 500.0)
"""Sim seconds per wall second the console can choose."""
STEPS = ((100.0, DT_S), (250.0, 0.25), (float("inf"), 0.5))
"""Control and physics step [s] by speed: (up to this speed, step). Larger
steps at high speed keep the tick rate near 1000/s so the loop keeps up.
Tested on the Normal scenario against the 0.1 s run: same mode sequence within
about 12 s, pass pointing within about 0.2 deg (median 0.39-0.41 deg), no
faults."""


def step_for(speed: float) -> float:
    """Control and physics step [s] for a speed."""
    return next(step for upper, step in STEPS if speed <= upper)
STABLE_HOLD_WALL_S = 3.0
"""Wall seconds the detumble scenario holds once stable before it restarts."""
STREAM_HZ_RUNNING = 30.0
STREAM_HZ_PAUSED = 5.0
STEP_BUDGET_S = 0.02
"""Wall seconds the sim thread steps before it sleeps briefly and lets the
stream threads run."""
LOG_EVERY_S = 1.0
_LOCAL_HOSTS = {"localhost", "127.0.0.1", "::1", "[::1]"}
_RAD2DEG = 180.0 / np.pi


def attitude_lvlh_deg(q: np.ndarray, r_eci: np.ndarray, v_eci: np.ndarray) -> dict[str, float]:
    """Body attitude relative to the local orbit frame (LVLH), as roll, pitch, yaw [deg].

    LVLH: x along the direction of travel (in the orbit plane), z to nadir,
    y opposite the orbit normal. Angles are the 3-2-1 (yaw, then pitch, then
    roll) rotation from LVLH to the body; all zero means body axes on LVLH.
    """
    z = -r_eci / np.linalg.norm(r_eci)
    h = np.cross(r_eci, v_eci)
    y = -h / np.linalg.norm(h)
    x = np.cross(y, z)
    body_from_eci = to_rotation_matrix(q)
    m = body_from_eci @ np.column_stack((x, y, z))  # body <- LVLH
    pitch = np.arcsin(np.clip(-m[0, 2], -1.0, 1.0))
    roll = np.arctan2(m[1, 2], m[2, 2])
    yaw = np.arctan2(m[0, 1], m[0, 0])
    return {"roll": float(roll * _RAD2DEG), "pitch": float(pitch * _RAD2DEG), "yaw": float(yaw * _RAD2DEG)}


def ground_track(r_eci: np.ndarray, v_eci: np.ndarray, earth_angle: float) -> tuple[float, float]:
    """Heading of the ground track [deg from north, clockwise] and ground speed [km/s].

    Uses the velocity relative to the rotating Earth, projected onto the local
    horizontal and scaled down to the surface.
    """
    c, s = np.cos(-earth_angle), np.sin(-earth_angle)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])  # ECEF <- ECI
    r = rot @ r_eci
    v = rot @ (v_eci - np.cross([0.0, 0.0, OMEGA_EARTH], r_eci))
    up = r / np.linalg.norm(r)
    east = np.cross([0.0, 0.0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    v_east, v_north = float(v @ east), float(v @ north)
    heading = (np.degrees(np.arctan2(v_east, v_north)) + 360.0) % 360.0
    ground_speed = np.hypot(v_east, v_north) * R_EARTH / np.linalg.norm(r) / 1000.0
    return float(heading), float(ground_speed)

SCENARIOS = [
    {"name": "normal", "label": "Normal", "start": "BOOT", "detail": "Boot \u2192 detumble \u2192 orient \u2192 operational"},
    {"name": "detumble", "label": "Detumble", "start": "DETUMBLE", "detail": "From launch until stable"},
    {"name": "operational", "label": "Operational", "start": "OPERATIONAL", "detail": "Cycles the pointing modes"},
]
"""Where the console can join the normal mode sequence (each is a ``run_demo`` preset)."""

MODES = [
    {"key": "BOOT", "label": "Boot"},
    {"key": "DETUMBLE", "label": "Detumble"},
    {"key": "ORIENT_TRANSITION", "label": "Orient"},
    {"key": "OPERATIONAL", "label": "Operational"},
    {"key": "SAFE", "label": "Safe"},
]
SUBMODES = [
    {"key": "SUN_POINT", "label": "Sun point", "detail": "Panel to sun"},
    {"key": "MOMENTUM_DUMP", "label": "Mom. Dump", "detail": "Momentum dump: unload wheels"},
    {"key": "GROUND_POINT", "label": "Ground point", "detail": "Notre Dame"},
    {"key": "GPS_POINT", "label": "GPS point", "detail": "Patch to zenith"},
]

LOG_COLUMNS = [
    "t", "mode", "reason", "event", "err_deg", "rate_dps",
    "q_w", "q_x", "q_y", "q_z", "q_target_w", "q_target_x", "q_target_y", "q_target_z",
    "omega_x_dps", "omega_y_dps", "omega_z_dps",
    "wheel_rpm_x", "wheel_rpm_y", "wheel_rpm_z", "wheel_torque_x_mNm", "wheel_torque_y_mNm", "wheel_torque_z_mNm",
    "h_wheels_mNms", "dipole_x", "dipole_y", "dipole_z", "torquer_current_x", "torquer_current_y", "torquer_current_z",
    "b_body_x_uT", "b_body_y_uT", "b_body_z_uT",
    "r_eci_x", "r_eci_y", "r_eci_z", "lat_deg", "lon_deg", "station_visible", "station_elevation_deg",
    "panel_sun_deg", "patch_station_deg", "patch_zenith_deg", "gps_fix_age_s",
]


def _deg(x: float) -> Optional[float]:
    value = float(x) * _RAD2DEG
    return value if np.isfinite(value) else None


class DemoService:
    """Runs one ``DemoLoop`` against the wall clock on a background thread."""

    def __init__(self, preset: str = "normal", speed: float = 50.0, running: bool = True,
                 log_dir: Optional[Path] = None) -> None:
        self.preset = preset
        self.speed = float(speed)
        self.running = running
        self.log_dir = Path(log_dir) if log_dir is not None else Path("logs") / "demo"
        self.rate_actual = 0.0
        self.rows: deque[list[Any]] = deque(maxlen=50_000)
        self.log_path: Optional[Path] = None
        self._log_file: Optional[TextIO] = None
        self._log_writer: Any = None
        self._event = ""
        self._next_log_t = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="demo-loop", daemon=True)
        self._new_loop(preset)

    # ---- lifecycle -----------------------------------------------------
    def _new_loop(self, preset: str) -> None:
        self._stable_at: Optional[float] = None
        # Scenarios with a random launch tumble get a new seed each run (a
        # different tumble and start attitude); the others repeat exactly.
        random_start = PRESETS[preset].tumble_deg_s is not None
        seed = int(np.random.default_rng().integers(1 << 31)) if random_start else 0
        self.loop = DemoLoop(preset=preset, seed=seed)
        self._apply_step()
        self.preset = preset
        self.loop.step()
        self.rows.clear()
        self._next_log_t = self.loop.physics.t

    @property
    def frame(self) -> Frame:
        """Display frame for the latest step (built on demand; call under the lock)."""
        return self.loop.frame()

    def _apply_step(self) -> None:
        self.loop.dt = step_for(self.speed)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._set_disk(False)

    def warp(self) -> float:
        """Current speed-up: sim seconds per wall second."""
        return self.speed

    def _loop(self) -> None:
        debt, last = 0.0, time.monotonic()
        window_start, window_sim = last, 0.0
        shown = None
        while not self._stop.is_set():
            now = time.monotonic()
            elapsed, last = now - last, now
            target = self.warp()
            shown = target if shown is None else shown + (target - shown) * min(1.0, elapsed * 2.5)
            if self.loop.stable:
                # Detumble scenario: hold the stable state on screen, then start over.
                if self._stable_at is None:
                    self._stable_at = now
                elif now - self._stable_at >= STABLE_HOLD_WALL_S:
                    with self._lock:
                        self._new_loop(self.preset)
                debt = 0.0
            elif self.running:
                debt = min(debt + elapsed * shown, 0.25 * max(shown, 1.0))
                # One tick per lock hold, so a stream reader waits at most one
                # tick for the newest frame (a batch under one hold made frames
                # arrive in bursts, many sim seconds apart).
                deadline = now + STEP_BUDGET_S
                while debt >= self.loop.dt and time.monotonic() < deadline:
                    with self._lock:
                        dt = self.loop.dt
                        t_before = self.loop.physics.t
                        if self.loop.physics.t < self.loop.t_end:
                            self.loop.step()
                        else:
                            self._restart()
                        debt -= dt
                        window_sim += dt
                        if self.loop.physics.t < t_before:
                            self._next_log_t = self.loop.physics.t
                        self._maybe_log()
            else:
                debt = 0.0
            if now - window_start >= 0.5:
                self.rate_actual = window_sim / (now - window_start)
                window_start, window_sim = now, 0.0
            self.shown_warp = shown
            time.sleep(0.004)

    def _restart(self) -> None:
        self.loop.reset()
        self.loop.step()

    # ---- recording -----------------------------------------------------
    def _maybe_log(self) -> None:
        # Checked on sim time so the frame is only built for rows that are logged.
        if self.loop.physics.t + 1e-9 < self._next_log_t:
            return
        self._next_log_t = self.frame.t + LOG_EVERY_S
        row = self._row(self.frame)
        self.rows.append(row)
        if self._log_writer is not None:
            self._log_writer.writerow(row)
            if len(self.rows) % 20 == 0:
                self._log_file.flush()

    def _row(self, f: Frame) -> list[Any]:
        geo = self._geometry(f)
        rpm = f.wheel_speeds * 60.0 / (2.0 * np.pi)
        row = [
            round(f.t, 3), mode_label(f.mode, f.submode), f.mode_reason, self._event,
            _deg(f.pointing_error_rad), f.rate_rad_s * _RAD2DEG, *f.q_true, *f.q_target,
            *(np.asarray(f.omega_body) * _RAD2DEG), *rpm, *(np.asarray(f.wheel_torques) * 1e3),
            f.h_wheels * 1e3, *f.dipole, *f.torquer_currents, *(np.asarray(f.b_body) * 1e6),
            *geo["r_eci"], geo["lat_deg"], geo["lon_deg"], int(f.station_visible), geo["station_elevation_deg"],
            _deg(f.panel_sun_angle_rad), _deg(f.patch_station_angle_rad), _deg(f.patch_zenith_angle_rad), f.gps_fix_age_s,
        ]
        self._event = ""
        return ["" if v is None else v for v in row]

    def _set_disk(self, enabled: bool) -> None:
        if not enabled:
            if self._log_file is not None:
                self._log_file.close()
            self._log_file, self._log_writer, self.log_path = None, None, None
            return
        if self._log_file is not None:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        self.log_path = self.log_dir / f"shamrock_demo_{stamp}.csv"
        self._log_file = self.log_path.open("w", newline="")
        self._log_writer = csv.writer(self._log_file, lineterminator="\n")
        self._log_writer.writerow(LOG_COLUMNS)
        self._log_writer.writerows(self.rows)
        self._log_file.flush()

    def export_csv(self) -> str:
        with self._lock:
            buffer = io.StringIO()
            writer = csv.writer(buffer, lineterminator="\n")
            writer.writerow(LOG_COLUMNS)
            writer.writerows(self.rows)
            return buffer.getvalue()

    # ---- what the console sees ------------------------------------------
    def _geometry(self, f: Frame) -> dict[str, Any]:
        inputs = self.loop.inputs
        r_eci, v_eci = inputs.orbit_truth(f.t)
        station_eci, _ = inputs.station_eci(f.t)
        view = inputs.station_view(r_eci, v_eci, f.t)
        angle = inputs.earth_angle(f.t)
        c, s = np.cos(-angle), np.sin(-angle)
        x, y, z = r_eci
        r_ecef = np.array([c * x - s * y, s * x + c * y, z])
        lat = np.arcsin(r_ecef[2] / np.linalg.norm(r_ecef)) * _RAD2DEG
        lon = (np.degrees(np.arctan2(r_ecef[1], r_ecef[0])) + 180.0) % 360.0 - 180.0
        return {
            "r_eci": r_eci, "v_eci": v_eci, "station_eci": station_eci, "earth_angle": angle,
            "lat_deg": float(lat), "lon_deg": float(lon),
            "alt_km": float((np.linalg.norm(r_eci) - R_EARTH) / 1000.0),
            "station_elevation_deg": float(view.elevation_rad * _RAD2DEG),
        }

    def _orbit_share_pct(self) -> dict[str, float]:
        """Percent of the last orbit (rolling) spent in each mode, keyed like ``mode_key`` in the console."""
        share, _ = self.loop.mode_share(float(self.loop.inputs.period_s))
        return {key: round(100.0 * frac, 2) for key, frac in share.items()}

    def frame_json(self) -> dict[str, Any]:
        with self._lock:
            f = self.frame
            geo = self._geometry(f)
            label = mode_label(f.mode, f.submode)
            has_target = bool(np.isfinite(f.pointing_error_rad))
            max_speed = self.loop.config.spacecraft.wheels[0].max_speed
            aim_label, aim = {
                "GROUND POINT": ("Comm patch to station", f.patch_station_angle_rad),
                "GPS POINT": ("GPS patch to zenith", f.patch_zenith_angle_rad),
            }.get(label, ("Solar panel to sun", f.panel_sun_angle_rad))
            submode = f.submode.name if (f.mode is Mode.OPERATIONAL and f.submode is not None) else None
            heading, ground_speed = ground_track(geo["r_eci"], geo["v_eci"], geo["earth_angle"])
            return {
                "t": round(f.t, 3), "t_rel": round(f.t - self.loop.t_start, 3),
                "running": self.running, "scenario": self.preset, "speed": self.speed, "dt": self.loop.dt,
                "rate_actual": round(self.rate_actual, 2),
                "mode": f.mode.name, "submode": submode, "reason": f.mode_reason,
                "stable": bool(self.loop.stable),
                "earth_angle": geo["earth_angle"],
                "r_eci": geo["r_eci"].tolist(), "v_eci": geo["v_eci"].tolist(),
                "lat_deg": geo["lat_deg"], "lon_deg": geo["lon_deg"], "alt_km": geo["alt_km"],
                "q": f.q_true.tolist(), "q_target": f.q_target.tolist() if has_target else None,
                "err_deg": _deg(f.pointing_error_rad),
                "aim_label": aim_label, "aim_deg": _deg(aim),
                "rate_dps": f.rate_rad_s * _RAD2DEG,
                "wheel_rpm": (f.wheel_speeds * 60.0 / (2.0 * np.pi)).tolist(),
                "wheel_saturated": [bool(abs(w) >= 0.8 * max_speed) for w in f.wheel_speeds],
                "h_wheels_mNms": f.h_wheels * 1e3,
                "torquers_on": bool(np.linalg.norm(f.dipole) > 0.02),
                "sun_eci": self.loop.inputs.sun_eci(f.t).tolist(),
                "utc": self.loop.inputs.utc(f.t),
                "eclipse": bool(f.eclipse),
                "downlink": bool(f.downlink),
                "comm_off_boresight_deg": _deg(f.patch_station_angle_rad),
                "gps_locked": bool(f.gps_locked),
                "gps_off_zenith_deg": _deg(f.patch_zenith_angle_rad),
                "gps_fix_age_s": round(float(f.gps_fix_age_s), 1),
                "station_eci": geo["station_eci"].tolist(),
                "station_visible": bool(f.station_visible), "station_elevation_deg": geo["station_elevation_deg"],
                "orbit_share_pct": self._orbit_share_pct(),
                "attitude_lvlh_deg": attitude_lvlh_deg(f.q_true, geo["r_eci"], geo["v_eci"]),
                "heading_deg": heading,
                "speed_km_s": float(np.linalg.norm(geo["v_eci"]) / 1000.0),
                "ground_speed_km_s": ground_speed,
                "disk": self._log_file is not None, "rows": len(self.rows),
                "log_path": str(self.log_path) if self.log_path else None,
            }

    def config(self) -> dict[str, Any]:
        with self._lock:
            sc = self.loop.config.spacecraft
            inputs, scenario = self.loop.inputs, self.loop.inputs.scenario
            torquer = sc.torquers[0]
            return {
                "name": "SHAMROCK",
                "dt": DT_S,
                "steps": [{"up_to_speed": None if upper == float("inf") else upper, "dt": step} for upper, step in STEPS],
                "orbit": {
                    "altitude_km": scenario.altitude_m / 1000.0,
                    "inclination_deg": float(np.degrees(scenario.inclination_rad)),
                    "period_s": float(inputs.period_s),
                },
                "station": {
                    "name": "Notre Dame",
                    "lat_deg": float(np.degrees(scenario.station_lat_rad)),
                    "lon_deg": float(np.degrees(scenario.station_lon_rad)),
                    "min_elevation_deg": float(np.degrees(scenario.min_elevation_rad)),
                },
                "spacecraft": {
                    "dimensions_m": np.asarray(sc.dimensions).tolist(),
                    "comm_patch_normal_body": np.asarray(sc.comm_patch_normal_body).tolist(),
                    "gps_patch_normal_body": np.asarray(sc.gps_patch_normal_body).tolist(),
                    "panel_normal_body": np.asarray(sc.panel_normal_body).tolist(),
                    "wheel_axes_body": np.asarray(sc.wheel_matrix).T.tolist(),
                    "wheel_max_rpm": float(sc.wheels[0].max_speed * 60.0 / (2.0 * np.pi)),
                    "comm_half_beamwidth_deg": float(np.degrees(sc.comm_half_beamwidth)),
                    "gps_half_fov_deg": float(np.degrees(sc.gps_half_fov)),
                    "torquer_max_dipole": float(torquer.dipole_per_amp * min(torquer.max_voltage / torquer.resistance, torquer.max_current)),
                },
                "scenarios": SCENARIOS,
                "modes": MODES,
                "submodes": SUBMODES,
                "speeds": [int(v) for v in SPEEDS],
            }

    # ---- commands ----------------------------------------------------
    def command(self, name: str, value: Any = None) -> None:
        """Apply one console command. Raises ``ValueError`` on a bad command."""
        if name == "play":
            self.running = True
        elif name == "pause":
            self.running = False
        elif name in ("scenario", "reset"):
            choice = self.preset if name == "reset" else value
            if choice not in [s["name"] for s in SCENARIOS]:
                raise ValueError(f"unknown scenario {value!r}; choose from {', '.join(s['name'] for s in SCENARIOS)}")
            with self._lock:
                self._set_disk(False)
                self._new_loop(str(choice))
        elif name == "speed":
            if isinstance(value, bool) or not isinstance(value, (int, float)) or float(value) not in SPEEDS:
                raise ValueError(f"speed must be one of {SPEEDS}")
            self.speed = float(value)
            with self._lock:
                self._apply_step()
        elif name == "disk":
            with self._lock:
                self._set_disk(bool(value))
        elif name == "mark":
            with self._lock:
                self._event = " ".join(str(value or "mark").split())[:80]
        else:
            raise ValueError(f"unknown command {name!r}")


class _Handler(BaseHTTPRequestHandler):
    service: DemoService
    serve_static: bool = True
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:  # quiet by default
        pass

    def _send(self, status: int, body: bytes, content_type: str, extra: Optional[dict[str, str]] = None) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
        self._send(status, json.dumps(payload).encode(), "application/json")

    def _origin_allowed(self) -> bool:
        origin = self.headers.get("Origin")
        return not origin or (urlparse(origin).hostname or "") in _LOCAL_HOSTS

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/config":
            self._json(self.service.config())
        elif path == "/api/health":
            self._json({"ok": True})
        elif path == "/api/export.csv":
            name = time.strftime("shamrock_demo_%Y%m%d_%H%M%S.csv")
            self._send(HTTPStatus.OK, self.service.export_csv().encode(), "text/csv; charset=utf-8",
                       {"Content-Disposition": f'attachment; filename="{name}"'})
        elif path == "/api/stream":
            self._stream()
        elif path.startswith("/api/"):
            self._json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)
        elif self.serve_static:
            self._static(path)
        else:
            self._json({"ok": False, "error": "this server is API only"}, HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:
        if urlparse(self.path).path != "/api/command":
            self._json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)
            return
        if not self._origin_allowed():
            self._json({"ok": False, "error": "commands are accepted from this machine only"}, HTTPStatus.FORBIDDEN)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 4096:
                raise ValueError("command too large")
            payload = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(payload, dict) or not isinstance(payload.get("cmd"), str):
                raise ValueError('expected {"cmd": name, "value": optional}')
            self.service.command(payload["cmd"], payload.get("value"))
        except (ValueError, json.JSONDecodeError) as error:
            self._json({"ok": False, "error": str(error)}, HTTPStatus.BAD_REQUEST)
            return
        self._json({"ok": True})

    def _stream(self) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        try:
            next_at = time.monotonic()
            while True:
                frame = self.service.frame_json()
                self.wfile.write(b"data: " + json.dumps(frame).encode() + b"\n\n")
                self.wfile.flush()
                # Pace on a fixed schedule, so the time spent building and
                # sending a frame does not stretch the interval. After a stall
                # (more than one period late) start the schedule again.
                period = 1.0 / (STREAM_HZ_RUNNING if frame["running"] else STREAM_HZ_PAUSED)
                next_at += period
                now = time.monotonic()
                if next_at < now - period:
                    next_at = now
                time.sleep(max(0.0, next_at - now))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
            pass

    def _static(self, path: str) -> None:
        if not WEB_DIST.is_dir():
            page = ("<!doctype html><meta charset='utf-8'><title>SHAMROCK Simulator</title>"
                    "<body style='font:16px/1.5 system-ui;max-width:40rem;margin:4rem auto;padding:0 1rem'>"
                    "<h1>The simulator is running, but the console is not built.</h1>"
                    "<pre>cd simulator/web\nnpm install\nnpm run build</pre></body>")
            self._send(HTTPStatus.OK, page.encode(), "text/html; charset=utf-8")
            return
        relative = path.lstrip("/") or "index.html"
        target = (WEB_DIST / relative).resolve()
        if WEB_DIST not in target.parents and target != WEB_DIST:
            self._json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)
            return
        if not target.is_file():
            if "." in Path(relative).name:
                self._json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)
                return
            target = WEB_DIST / "index.html"
        content_type = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
        if content_type.startswith("text/") or content_type in ("application/javascript", "application/json"):
            content_type += "; charset=utf-8"
        self._send(HTTPStatus.OK, target.read_bytes(), content_type)


def make_server(service: DemoService, host: str = "127.0.0.1", port: int = 1842,
                serve_static: bool = True) -> ThreadingHTTPServer:
    """Build (but do not start) the HTTP server for ``service``."""
    handler = type("Handler", (_Handler,), {"service": service, "serve_static": serve_static})
    server = ThreadingHTTPServer((host, port), handler)
    server.daemon_threads = True
    return server
