"""Banquet demo: the closed-loop run (sensors -> control -> wheels -> physics).

Purpose:  Run one control tick the way the README describes it, using the real
          flight pointing and control code, and hand each tick's result to the
          display (Step 6) as a ``Frame``.
Inputs:   ``--duration``: on-screen length of the whole storyline [s]; the
          speed-up (time warp) is computed from it.
Outputs:  ``Frame`` records; ``--headless`` prints a text summary.
Status:   [NEW] demo-only, not flight code
Port from: none

One tick:
    sensor shims (gyro, GPS, sun sensor, magnetometer) -> condition_sun
      -> StateEstimate -> executive StateManager (BOOT, DETUMBLE, ORIENT_TRANSITION,
         OPERATIONAL, SAFE handlers from cloversat/executive)
      -> ModeCommand + target (sun_target / ground_target / gps_target)
      -> Controller.step -> allocate_wheel_torque + coil voltages
      -> torquer coils -> DemoPhysics.step (wheels plus m x B)

Presets (``--preset``), each a place to join the normal mode sequence:
    normal       Launch tumble, BOOT -> DETUMBLE -> ORIENT -> OPERATIONAL, which
                 then cycles its pointing sub-modes on its own (default).
    detumble     Launch tumble in DETUMBLE until the rates are stable; then it
                 holds briefly and starts again.
    operational  Already pointed at the sun with stored wheel momentum:
                 OPERATIONAL from the start (dump, Notre Dame pass, GPS fix).
    pass         The original segment: ground point during the Notre Dame pass.
Every preset restarts when it reaches the end. Modes are chosen by the real
executive (``cloversat/executive``); nothing overrides them.

Run from the repo root:
    python -m tools.demo.run_demo                             # normal (Esc quits)
    python -m tools.demo.run_demo --preset pass --duration 70
    python -m tools.demo.run_demo --fullscreen
    python -m tools.demo.run_demo --headless                  # text only

The window needs (demo-only, not in requirements.txt):
    .venv/bin/pip install pygame PyOpenGL pyquaternion matplotlib
"""
from __future__ import annotations

import argparse
from collections import deque
import math
from datetime import datetime, timezone
import warnings
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from cloversat.config.demo_profile import build_demo_config
from cloversat.config.estimation_params import EstimationParams
from cloversat.control.controller import Controller
from cloversat.control.gps_target import gps_target
from cloversat.control.roll_reference import orbit_normal, pick_roll_reference
from cloversat.control.ground_target import ground_target
from cloversat.control.sun_target import sun_target
from cloversat.control.wheel_allocation import allocate_wheel_torque
from cloversat.datatypes.command_types import Mode, ModeCommand, SubMode
from cloversat.datatypes.state_types import AttitudeTarget, StateEstimate
from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.estimation.antenna_model import in_beam
from cloversat.estimation.sun_conditioning import condition_sun
from cloversat.geometry.quaternion import error_quaternion, rotate_vector, unit
from cloversat.geometry.vector_math import cross, dot3, norm3

from cloversat.config import demo_profile
from cloversat.config.executive_params import ExecutiveParams
from cloversat.devices.sim.storage_sim import StorageSim
from cloversat.devices.sim.torquer_sim import TorquerSim
from cloversat.executive.boot_mode import BootMode
from cloversat.executive.detumble_mode import DetumbleMode
from cloversat.executive.fdir_checks import FdirFlags
from cloversat.executive.operational_mode import OperationalMode, SubmodeRules
from cloversat.executive.orient_transition_mode import OrientTransitionMode
from cloversat.executive.persistence import Persistence
from cloversat.executive.safe_mode import SafeMode
from cloversat.executive.state_manager import StateManager, Transition

from tools.demo.inputs import DemoInputs, DemoScenario, _rk4_j2
from tools.demo.physics import DemoPhysics
from tools.demo.sensors import DemoGps, DemoGyro, DemoMagnetometer, DemoSunSensor, fix_to_eci

T_START_S = 250.0  # [s] sim time the segment starts (about 2 min before the pass)
T_END_S = 1000.0  # [s] sim time the segment ends (a few minutes after the pass)
DT_S = 0.1  # [s] physics and control step
DEFAULT_DURATION_S = 70.0  # [s] on-screen length of the segment
MAX_SMOOTH_WARP = 30.0  # above this, slews last a fraction of a second on screen


def warp_for_duration(duration_s: float, t_start: float = T_START_S, t_end: float = T_END_S) -> float:
    """Speed-up that fits the whole segment into ``duration_s`` seconds on screen."""
    if duration_s <= 0.0:
        raise ValueError("duration must be positive")
    warp = (t_end - t_start) / duration_s
    if warp > MAX_SMOOTH_WARP:
        warnings.warn(
            f"duration {duration_s:.0f} s needs a {warp:.0f}x speed-up; "
            f"slews will look like jumps above about {MAX_SMOOTH_WARP:.0f}x",
            stacklevel=2,
        )
    return warp


@dataclass(frozen=True)
class Preset:
    """One way to start the demo: where it joins the normal mode sequence.

    Attributes:
        name: Preset name for ``--preset``.
        t_start: Sim time the run starts [s].
        t_end: Sim time the run restarts [s].
        pass_time_s: Sim time of the overhead Notre Dame pass [s].
        initial_mode: Mode the executive starts in.
        omega0_deg_s: Starting body rate [deg/s] (a launch tumble).
        tumble_deg_s: When set, (low, high): the launch tumble is drawn from
            the run's seed instead, a random direction with a magnitude
            uniform in this range [deg/s]; ``omega0_deg_s`` is then unused.
        wheel_rpm0: Starting wheel speeds [RPM] (stored momentum to dump).
        gps_refix_period_s: GPS fix age that triggers GPS point [s]; None = off.
        start_on_sun: Start already pointed at the sun (skips the slew).
        stop_when_stable: Hold in DETUMBLE once it would exit, then restart.
        real_world: Real date, Earth rotation, sun, eclipses and a J2 orbit,
            with the GPS antenna model (see ``inputs.py``).
        ground_point_from_deg: Station elevation at which ground point
            starts [deg]; None uses the coverage mask. Starting at the horizon
            lets the slew finish before coverage begins.
        initial_fix_age_s: Age of the last GPS fix when the run starts [s].
    """

    name: str
    t_start: float
    t_end: float
    pass_time_s: float
    initial_mode: Mode = Mode.DETUMBLE
    omega0_deg_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    tumble_deg_s: Optional[tuple[float, float]] = None
    wheel_rpm0: tuple[float, ...] = ()
    gps_refix_period_s: Optional[float] = None
    start_on_sun: bool = False
    stop_when_stable: bool = False
    real_world: bool = False
    ground_point_from_deg: Optional[float] = None
    initial_fix_age_s: float = 0.0


LAUNCH_TUMBLE_DEG_S = (7.1, -5.7, 4.2)
"""Normal's launch tumble [deg/s]: about 10 deg/s, a common design tip-off
rate for CubeSat deployers. Fixed, so detumble (about 48 min) always ends
before the Notre Dame pass."""
LAUNCH_TUMBLE_RANGE_DEG_S = (6.0, 12.0)
"""Detumble scenario's launch tumble magnitude range [deg/s], random
direction. Detumble time depends mostly on the spin direction relative to the
field: from 6-12 deg/s it took 4 to over 75 min across 12 seeds."""
STORED_WHEEL_RPM = (340.0, -300.0, 320.0)

DEMO_EPOCH_UTC = datetime(2026, 11, 30, 15, 0, tzinfo=timezone.utc).timestamp()
"""Sim time 0 in the real-world presets (a fixed date, so runs repeat)."""

GPS_REFIX_PERIOD_S = 2700.0
"""Fix age [s] that starts GPS point: every 45 minutes."""
GPS_ACQUIRE_TIMEOUT_S = 600.0
"""A GPS point attempt gives up after this [s] (a warm start fits; a cold one may not)."""
GPS_RETRY_WAIT_S = 300.0
"""Wait [s] after a failed attempt before the one retry."""
GPS_RETRY_TIMEOUT_S = 1200.0
"""The retry's longer limit [s]; if it fails too, GPS point waits a full refix period."""
"""Fix age that sends OPERATIONAL to GPS point [s] (placeholder)."""

PRESETS: dict[str, Preset] = {
    "normal": Preset(
        name="normal", t_start=0.0, t_end=float("inf"), pass_time_s=4550.0, initial_mode=Mode.BOOT,
        omega0_deg_s=LAUNCH_TUMBLE_DEG_S, gps_refix_period_s=GPS_REFIX_PERIOD_S,
        real_world=True, ground_point_from_deg=0.0,
    ),
    "detumble": Preset(
        name="detumble", t_start=0.0, t_end=8000.0, pass_time_s=7900.0, initial_mode=Mode.DETUMBLE,
        tumble_deg_s=LAUNCH_TUMBLE_RANGE_DEG_S, stop_when_stable=True, real_world=True,
    ),
    "operational": Preset(
        name="operational", t_start=0.0, t_end=float("inf"), pass_time_s=700.0, initial_mode=Mode.OPERATIONAL,
        wheel_rpm0=STORED_WHEEL_RPM, gps_refix_period_s=GPS_REFIX_PERIOD_S, start_on_sun=True,
        real_world=True, ground_point_from_deg=0.0, initial_fix_age_s=2.0 * GPS_REFIX_PERIOD_S,
    ),
    "pass": Preset(name="pass", t_start=T_START_S, t_end=T_END_S, pass_time_s=600.0),
}
"""Available presets by name."""

STABLE_HOLD_S = 30.0
"""Sim seconds the ``detumble`` preset holds once stable before restarting."""


def demo_executive_params() -> ExecutiveParams:
    """``ExecutiveParams`` with the mode thresholds the handlers need (placeholders, OQ-4/5)."""
    return ExecutiveParams(
        detumble_rate_threshold=np.radians(0.5),
        detumble_hold_s=5.0,
        pointing_error_tolerance=np.radians(3.0),
        rate_tolerance=np.radians(30.0),
    )


class _HoldingDetumble(DetumbleMode):
    """DETUMBLE that reports stable instead of leaving (the ``detumble`` preset)."""

    def next_mode(self, estimate, flags, t):
        nxt = super().next_mode(estimate, flags, t)
        if nxt is not None:
            self.reason = "stable"
        return None


def mode_label(mode: Mode, submode: Optional[SubMode]) -> str:
    """Display name of a mode: the sub-mode in OPERATIONAL, else the mode."""
    if mode is Mode.OPERATIONAL and submode is not None:
        return submode.value.replace("_", " ").upper()
    if mode is Mode.ORIENT_TRANSITION:
        return "ORIENT"
    return mode.value.replace("_", " ").upper()


@dataclass
class Frame:
    """What one tick produced, for the display and for checks.

    Attributes:
        t: Sim time [s].
        submode: Active pointing sub-mode.
        q_true: True attitude, inertial -> body.
        q_target: Commanded target attitude.
        omega_body: True body rate [rad/s].
        wheel_speeds: Wheel speeds [rad/s].
        wheel_torques: Commanded per-wheel torques [N*m].
        sun_body: True sun direction, body frame (unit).
        station_body: True station direction, body frame (unit).
        station_visible: Station sees the satellite.
        pointing_error_rad: Angle between true and target attitude [rad].
        panel_sun_angle_rad: Angle between the panel normal and the sun [rad].
        patch_station_angle_rad: Angle between the comm patch and the station [rad].
        mode: Active mode.
        mode_reason: Why the mode last changed (for the display).
        rate_rad_s: True body rate magnitude [rad/s].
        b_body: True field, body frame [T].
        dipole: Dipole the coils are making [A*m^2], body frame.
        torquer_currents: Coil currents [A].
        h_wheels: Wheel momentum magnitude [N*m*s].
        gps_fix_age_s: Seconds since the last valid GPS fix.
        patch_zenith_angle_rad: Angle between the GPS patch and zenith [rad].
        gps_locked: The GPS receiver is tracking (its patch sees the sky).
        eclipse: The satellite is in Earth's shadow.
        downlink: The station is above its mask and inside the comm patch
            beam, so it can hear the satellite (no uplink: coverage only).
    """

    t: float
    submode: SubMode
    q_true: Quat
    q_target: Quat
    omega_body: Vec3
    wheel_speeds: np.ndarray
    wheel_torques: np.ndarray
    sun_body: Vec3
    station_body: Vec3
    station_visible: bool
    pointing_error_rad: float
    panel_sun_angle_rad: float
    patch_station_angle_rad: float
    mode: Mode = Mode.OPERATIONAL
    mode_reason: str = ""
    rate_rad_s: float = 0.0
    b_body: Vec3 = field(default_factory=lambda: np.zeros(3))
    dipole: Vec3 = field(default_factory=lambda: np.zeros(3))
    torquer_currents: np.ndarray = field(default_factory=lambda: np.zeros(3))
    h_wheels: float = 0.0
    gps_fix_age_s: float = 0.0
    patch_zenith_angle_rad: float = 0.0
    gps_locked: bool = True
    eclipse: bool = False
    downlink: bool = False


def dipole_to_volts(dipole_body: Vec3, torquers) -> np.ndarray:
    """Coil voltages for a dipole request, scaled together to the drive limit.

    Demo stand-in for ``control/torquer_allocation`` (being written
    separately). Scaling all coils by one factor keeps the dipole's direction,
    which the momentum dump needs (see ``momentum_dump_law``).
    """
    volts = np.array(
        [float(np.dot(dipole_body, t.axis_body)) / t.dipole_per_amp * t.resistance for t in torquers]
    )
    limits = np.array([t.max_voltage for t in torquers])
    over = float(np.max(np.abs(volts) / limits)) if volts.size else 0.0
    return volts / over if over > 1.0 else volts


MODE_HISTORY_S = 7200.0
"""Sim seconds of mode history kept for ``mode_share`` (more than one orbit)."""


def _angle(a: Vec3, b: Vec3) -> float:
    return math.acos(min(1.0, max(-1.0, dot3(a, b))))


def _quat_angle(q_a: Quat, q_b: Quat) -> float:
    return 2.0 * math.acos(min(1.0, abs(float(error_quaternion(q_a, q_b)[0]))))


class DemoLoop:
    """The banquet demo's closed loop. Call ``advance`` once per display frame."""

    def __init__(
        self,
        seed: int = 0,
        t_start: Optional[float] = None,
        t_end: Optional[float] = None,
        preset: str = "pass",
    ) -> None:  # "pass" by default so the original storyline stays the library default
        if preset not in PRESETS:
            raise ValueError(f"unknown preset {preset!r}; choose from {', '.join(PRESETS)}")
        self.preset = PRESETS[preset]
        self.seed = seed
        self.dt = DT_S  # control and physics step [s]; the server raises it for very high speeds
        self.t_start = self.preset.t_start if t_start is None else t_start
        self.t_end = self.preset.t_end if t_end is None else t_end
        self.config = build_demo_config()
        self.estimation_params = EstimationParams()
        self.reset()

    def reset(self) -> None:
        """Start the segment again from the same random attitude (repeatable)."""
        sc = self.config.spacecraft
        rng = np.random.default_rng(self.seed)
        q0 = unit(rng.normal(size=4))  # random start attitude, so the sun acquisition is visible

        preset = self.preset
        self.inputs = DemoInputs(DemoScenario(
            seed=self.seed, pass_time_s=preset.pass_time_s,
            epoch_utc=DEMO_EPOCH_UTC if preset.real_world else None,
        ))
        if preset.start_on_sun:
            r0, v0 = self.inputs.orbit_truth(self.t_start)
            q0 = self._sun_target(q0, r0, v0, self.inputs.sun_eci(self.t_start)).q_target
        wheel_speeds0 = None
        if preset.wheel_rpm0:
            wheel_speeds0 = np.array(preset.wheel_rpm0, dtype=np.float64) * 2.0 * np.pi / 60.0
        self.physics = DemoPhysics(
            inertia_body=sc.inertia_body,
            wheel_inertia=sc.wheels[0].spin_axis_inertia,
            wheel_matrix=sc.wheel_matrix,
            wheel_max_speed=sc.wheels[0].max_speed,
            q0=q0,
            omega0_body=self._launch_tumble(),
            wheel_speeds0=wheel_speeds0,
        )
        self.physics.t = self.t_start
        self.gyro = DemoGyro(self.physics, self.inputs)
        if preset.real_world:
            self.gps = DemoGps(self.physics, self.inputs, sc.gps_patch_normal_body, sc.gps_half_fov)
        else:
            self.gps = DemoGps(self.physics, self.inputs)
        # Orbit knowledge: the last fix, carried forward between fixes. The run
        # starts with the launch orbit known (as from a TLE).
        r_start, v_start = self.inputs.orbit_truth(self.t_start)
        self._orbit_state = np.concatenate((r_start, v_start))
        self._orbit_t = self.t_start
        self.last_fix_t = self.t_start - preset.initial_fix_age_s
        self.sun_sensor = DemoSunSensor(self.physics, self.inputs)
        self.magnetometer = DemoMagnetometer(self.physics, self.inputs)
        self.torquers = TorquerSim(sc.torquers, inductance=demo_profile.TORQUER_INDUCTANCE)
        for device in (self.gyro, self.gps, self.sun_sensor, self.magnetometer, self.torquers):
            device.init()
        self.controller = Controller(self.config.control, sc)
        self._build_executive()
        self._frame: Optional[Frame] = None  # display frame for the last step, built when asked for
        self._step_out: Optional[tuple] = None
        # Recent mode history for "share of the last orbit": [key, start, end] runs,
        # key the sub-mode while OPERATIONAL, else the mode. Pruned to one orbit.
        self.mode_runs: deque[list] = deque()

    def _build_executive(self) -> None:
        """The real executive: StateManager over the flight mode handlers."""
        preset, control = self.preset, self.config.control
        params = demo_executive_params()
        self.fdir_flags = FdirFlags(valid=True)  # healthy: the demo injects no faults
        self.storage = StorageSim()
        self.storage.init()
        detumble_cls = _HoldingDetumble if preset.stop_when_stable else DetumbleMode
        self.operational = OperationalMode(
            params,
            SubmodeRules(
                dump_h_start=control.dump_h_start,
                dump_h_stop=control.dump_h_stop,
                gps_refix_period_s=preset.gps_refix_period_s,
                gps_acquire_timeout_s=GPS_ACQUIRE_TIMEOUT_S,
                gps_retry_wait_s=GPS_RETRY_WAIT_S,
                gps_retry_timeout_s=GPS_RETRY_TIMEOUT_S,
            ),
            station_visible=self._ground_point_wanted,
            gps_fix_age=lambda t: t - self.last_fix_t,
        )
        self.handlers = {
            Mode.BOOT: BootMode(params, Persistence(self.storage), restore_time=lambda: self.physics.t),
            Mode.DETUMBLE: detumble_cls(params),
            Mode.ORIENT_TRANSITION: OrientTransitionMode(
                params, sun_error=lambda est: self._error_to(SubMode.SUN_POINT, est)
            ),
            Mode.OPERATIONAL: self.operational,
            Mode.SAFE: SafeMode(params),
        }
        self.transitions: list[Transition] = []
        self.executive = StateManager(params, self.handlers, preset.initial_mode, on_transition=self.transitions.append)
        self._s_body_measured: Optional[Vec3] = None
        self._target_cache: dict = {}
        self._view_cache: tuple = (None, None)
        self.stable_since: Optional[float] = None

    def _downlink(self, view) -> bool:
        """True station geometry: above the mask and inside the comm patch beam."""
        sc = self.config.spacecraft
        if not view.visible or sc.comm_half_beamwidth is None:
            return False
        return in_beam(self.physics.q, sc.comm_patch_normal_body, view.direction_eci, sc.comm_half_beamwidth)

    def _ground_point_wanted(self, estimate: StateEstimate, t: float) -> bool:
        """Station high enough to point at: the preset's lead elevation, else the coverage mask."""
        view = self._station_view(estimate)
        lead = self.preset.ground_point_from_deg
        return view.visible if lead is None else view.elevation_rad >= np.radians(lead)

    def _error_to(self, submode: SubMode, estimate: StateEstimate) -> Optional[float]:
        """Flight-side angle from the estimated attitude to a sub-mode's target [rad]."""
        target = self._target(submode, estimate, self._s_body_measured)
        return _quat_angle(estimate.q, target.q_target) if target.valid else None

    @property
    def mode_reason(self) -> str:
        """Why the active mode is doing what it is (for the display)."""
        handler = self.handlers[self.executive.mode]
        reason = getattr(handler, "reason", "")
        if self.executive.mode is Mode.BOOT:
            return f"boot: {handler.boot_step.value.replace('_', ' ')}"
        if self.executive.mode is Mode.DETUMBLE and reason == "detumbling":
            last = self.transitions[-1] if self.transitions else None
            if last is not None and last.from_mode is Mode.ORIENT_TRANSITION:
                return "lost control: detumbling"
            if last is not None and last.from_mode is Mode.BOOT:
                return "boot complete: detumbling"
        return reason or self.executive.mode.value

    @property
    def stable(self) -> bool:
        """``detumble`` preset: the rates have met the exit criteria."""
        handler = self.handlers[Mode.DETUMBLE]
        return self.preset.stop_when_stable and getattr(handler, "reason", "") == "stable"

    # ---- One tick ----

    def _estimate(self) -> tuple[StateEstimate, Optional[Vec3], Vec3]:
        """Read the sensor shims into a StateEstimate, the conditioned sun vector, and B_body."""
        attitude = self.gyro.read_attitude()
        rate = self.gyro.read_gyro()
        gps = self.gps.read_gps()
        t = self.physics.t
        if gps.valid:
            r_eci, v_eci = fix_to_eci(gps.value, gps.t, self.inputs.earth_angle(gps.t))
            self._orbit_state, self._orbit_t = np.concatenate((r_eci, v_eci)), t
            self.last_fix_t = t
        else:
            # No fix: carry the orbit forward from the last one (gravity + J2).
            if t > self._orbit_t:
                self._orbit_state = _rk4_j2(self._orbit_state, t - self._orbit_t)
                self._orbit_t = t
            r_eci, v_eci = self._orbit_state[:3].copy(), self._orbit_state[3:].copy()
        eclipse = self.inputs.in_eclipse(t, r_eci)

        sun = condition_sun(
            self.sun_sensor.read_sun(),
            intensity=self.sun_sensor.read_sun_channels().value[0],
            in_eclipse=eclipse,
            params=self.estimation_params,
        )

        estimate = StateEstimate(
            t=self.physics.t,
            q=attitude.value,
            omega_body=rate.value,
            gyro_bias_body=np.zeros(3),
            r_eci=r_eci,
            v_eci=v_eci,
            # Truth wheel speeds stand in for Hall-sensor readings.
            h_wheels_body=self.physics.wheel_momentum_body(),
            in_eclipse=eclipse,
            attitude_valid=attitude.valid,
            rates_valid=rate.valid,
            orbit_valid=True,  # a fix now, or the last one carried forward
            wheels_valid=True,
        )
        return estimate, (sun.value if sun.valid else None), self.magnetometer.read_mag().value

    def _target(self, submode: SubMode, estimate: StateEstimate, s_body_measured: Optional[Vec3]) -> AttitudeTarget:
        """Pointing target for a sub-mode (sun target for orienting and dumping).

        Cached for the tick: the executive's error check and the command both
        ask for it with the same estimate.
        """
        key = (submode, estimate.t, id(estimate))
        cached = self._target_cache.get(key)
        if cached is None:
            if len(self._target_cache) > 8:
                self._target_cache.clear()
            cached = self._target_cache[key] = self._build_target(submode, estimate, s_body_measured)
        return cached

    def _station_view(self, estimate: StateEstimate):
        """Station geometry from the estimated orbit, cached for the tick."""
        key = (estimate.t, id(estimate))
        if self._view_cache[0] != key:
            self._view_cache = (key, self.inputs.station_view(estimate.r_eci, estimate.v_eci, estimate.t))
        return self._view_cache[1]

    def _build_target(self, submode: SubMode, estimate: StateEstimate, s_body_measured: Optional[Vec3]) -> AttitudeTarget:
        """Target for a sub-mode, with the roll set by ``control/roll_reference.py``.

        Ground and GPS point roll the side sun-sensor face toward the sun (so
        the sun stays measurable while Z is busy); sun point rolls it toward
        the orbit normal (steady roll, least wheel work). Each falls back when
        its preferred reference is within 15 deg of the primary direction.
        """
        sc = self.config.spacecraft
        sun_eci = self.inputs.sun_eci(estimate.t)
        side = sc.sun_sensor_normal_body
        normal = orbit_normal(estimate.r_eci, estimate.v_eci)
        if submode is SubMode.GROUND_POINT:
            view = self._station_view(estimate)
            return ground_target(
                station_dir_eci=view.direction_eci,
                station_rate_eci=view.rate_eci,
                comm_patch_normal_body=sc.comm_patch_normal_body,
                secondary_body=side,
                secondary_eci=pick_roll_reference(view.direction_eci, sun_eci, normal),
            )
        if submode is SubMode.GPS_POINT:
            return gps_target(
                r_eci=estimate.r_eci,
                gps_patch_normal_body=sc.gps_patch_normal_body,
                secondary_body=side,
                secondary_eci=pick_roll_reference(estimate.r_eci, sun_eci, normal),
            )
        return self._sun_target(estimate.q, estimate.r_eci, estimate.v_eci, sun_eci, s_body_measured)

    def _sun_target(self, q: Quat, r_eci: Vec3, v_eci: Vec3, sun_eci: Vec3,
                    s_body_measured: Optional[Vec3] = None) -> AttitudeTarget:
        """Panels to the sun; side sensor face to the orbit normal, else keep the current roll."""
        sc = self.config.spacecraft
        side = sc.sun_sensor_normal_body
        current_side = rotate_vector(np.array([q[0], -q[1], -q[2], -q[3]]), side)  # where it points now
        return sun_target(
            s_eci=sun_eci,
            r_eci=r_eci,
            panel_normal_body=sc.panel_normal_body,
            patch_normal_body=sc.comm_patch_normal_body,
            q=q,
            s_body_measured=s_body_measured,
            secondary_body=side,
            secondary_ref_eci=pick_roll_reference(sun_eci, orbit_normal(r_eci, v_eci), current_side),
        )

    def _mode_command(self, estimate: StateEstimate, s_body_measured: Optional[Vec3]) -> ModeCommand:
        """Step the executive, then attach the pointing target for its mode."""
        self._s_body_measured = s_body_measured
        command = self.executive.step(estimate, self.fdir_flags, estimate.t)
        if command.mode in (Mode.ORIENT_TRANSITION, Mode.OPERATIONAL):
            submode = command.submode if command.mode is Mode.OPERATIONAL else None
            command.target = self._target(submode or SubMode.SUN_POINT, estimate, s_body_measured)
        return command

    def tick(self) -> Frame:
        """Run one control tick and one physics step of ``self.dt`` (``DT_S`` unless changed)."""
        self.step()
        return self.frame()

    @property
    def last_frame(self) -> Optional[Frame]:
        """Display frame for the latest step, or None before the first."""
        return None if self._step_out is None else self.frame()

    def mode_share(self, window_s: float) -> tuple[dict[str, float], float]:
        """Fraction of the last ``window_s`` sim seconds spent in each mode.

        Keys are sub-mode names while OPERATIONAL (e.g. "GPS_POINT"), else mode
        names. Before a full window has run, the fractions are of the time
        run so far. Returns the fractions and the seconds they cover.
        """
        t = self.physics.t
        start = max(self.t_start, t - window_s)
        span = t - start
        out: dict[str, float] = {}
        if span <= 0.0:
            return out, 0.0
        for key, a, b in self.mode_runs:
            overlap = min(b, t) - max(a, start)
            if overlap > 0.0:
                out[key] = out.get(key, 0.0) + overlap / span
        return out, span

    def step(self) -> None:
        """One control tick and one physics step, without the display frame.

        The frame's truth-side geometry only feeds the display, so a caller
        that shows a fraction of the ticks (the server at high speed) builds
        it with ``frame()`` only when needed.
        """
        dt = self.dt
        sc = self.config.spacecraft
        estimate, s_body_measured, b_body_measured = self._estimate()
        command = self._mode_command(estimate, s_body_measured)

        actuator = self.controller.step(command, estimate, B_body=b_body_measured)
        wheel_torques = allocate_wheel_torque(
            actuator.wheel_torque_body, sc.wheel_matrix, self.config.control.max_wheel_torque
        )
        for axis, volts in enumerate(dipole_to_volts(actuator.dipole_body, sc.torquers)):
            self.torquers.set_torquer(axis, float(volts))

        # Coils settle through their R-L lag, then push on the true field.
        t0 = self.physics.t
        r_now, _ = self.inputs.orbit_truth(t0)
        b_true_body = rotate_vector(self.physics.q, self.inputs.mag_field_eci(t0, r_now))
        self.torquers.step(t0 + dt, dt)
        dipole = self.torquers.dipole_body()
        self.physics.step(wheel_torques, dt, tau_ext_body=cross(dipole, b_true_body))
        key = command.submode.name if (command.mode is Mode.OPERATIONAL and command.submode is not None) else command.mode.name
        runs, t_end = self.mode_runs, self.physics.t
        if runs and runs[-1][0] == key:
            runs[-1][2] = t_end
        else:
            runs.append([key, t_end - dt, t_end])
        # Keep a little over one orbit (the longest window asked for).
        while len(runs) > 1 and runs[0][2] < t_end - MODE_HISTORY_S:
            runs.popleft()
        self._step_out = (command, wheel_torques, b_true_body, dipole, np.array(self.torquers.currents, dtype=np.float64))
        self._frame = None

    def frame(self) -> Frame:
        """Display frame for the latest step (built once, on first request)."""
        if self._frame is not None:
            return self._frame
        if self._step_out is None:
            raise RuntimeError("no step has run yet")
        command, wheel_torques, b_true_body, dipole, currents = self._step_out
        sc = self.config.spacecraft

        # Truth-side numbers for the display (flight code never sees these).
        q_true = self.physics.q
        r_true, v_true = self.inputs.orbit_truth(self.physics.t)
        view_true = self.inputs.station_view(r_true, v_true, self.physics.t)
        sun_body = rotate_vector(q_true, self.inputs.sun_eci(self.physics.t))
        station_body = rotate_vector(q_true, view_true.direction_eci)
        zenith_body = rotate_vector(q_true, r_true / norm3(r_true))
        q_target = command.target.q_target if command.target is not None else q_true

        self._frame = Frame(
            t=self.physics.t,
            submode=command.submode,
            q_true=q_true.copy(),
            q_target=q_target.copy(),
            omega_body=self.physics.omega_body.copy(),
            wheel_speeds=self.physics.wheel_speeds.copy(),
            wheel_torques=wheel_torques,
            sun_body=sun_body,
            station_body=station_body,
            station_visible=view_true.visible,
            pointing_error_rad=_quat_angle(q_true, q_target) if command.target is not None else float("nan"),
            panel_sun_angle_rad=_angle(sc.panel_normal_body, sun_body),
            patch_station_angle_rad=_angle(sc.comm_patch_normal_body, station_body),
            mode=command.mode,
            mode_reason=self.mode_reason,
            rate_rad_s=norm3(self.physics.omega_body),
            b_body=b_true_body,
            dipole=dipole,
            torquer_currents=currents,
            h_wheels=norm3(self.physics.wheel_momentum_body()),
            gps_fix_age_s=self.physics.t - self.last_fix_t,
            patch_zenith_angle_rad=_angle(sc.gps_patch_normal_body, zenith_body),
            gps_locked=bool(getattr(self.gps, "locked", True)),
            eclipse=self.inputs.in_eclipse(self.physics.t, r_true),
            downlink=self._downlink(view_true),
        )
        return self._frame

    def warp(self, default: float) -> float:
        """Speed-up to show; presets no longer set their own, so ``default``."""
        return default

    def _stable_hold_over(self) -> bool:
        if not self.stable:
            self.stable_since = None
            return False
        if self.stable_since is None:
            self.stable_since = self.physics.t
        return self.physics.t - self.stable_since >= STABLE_HOLD_S

    def _launch_tumble(self) -> np.ndarray:
        """Starting body rate [rad/s]: the preset's fixed value, or one drawn from the seed."""
        if self.preset.tumble_deg_s is None:
            return np.radians(self.preset.omega0_deg_s)
        rng = np.random.default_rng([self.seed, 1])  # own stream: the other draws stay as they were
        low, high = self.preset.tumble_deg_s
        return unit(rng.normal(size=3)) * np.radians(rng.uniform(low, high))

    def advance(self, sim_seconds: float) -> Frame:
        """Run enough ticks to cover ``sim_seconds``; restart at the end of the segment."""
        steps = max(1, int(round(sim_seconds / self.dt)))
        for _ in range(steps):
            if self.physics.t >= self.t_end or self._stable_hold_over():
                self.seed += 1  # a new launch each time it loops
                self.reset()
            self.step()
        return self.frame()


def run_headless(duration_s: float, print_every_s: float = 25.0, preset: str = "pass") -> None:
    """Run one pass of a preset as fast as possible and print a summary line periodically."""
    loop = DemoLoop(preset=preset)
    warp = warp_for_duration(duration_s, loop.t_start, loop.t_end)
    speed = f"{duration_s:.0f} s on screen -> {warp:.1f}x speed-up"
    print(f"Preset {preset}: {loop.t_start:.0f}-{loop.t_end:.0f} s sim time, {speed}")
    print(f"{'t [s]':>7} {'mode':>14} {'err [deg]':>9} {'panel-sun':>9} {'patch-stn':>9} "
          f"{'wheels [RPM]':>24}  why")
    next_print = loop.t_start
    last_mode = None
    while loop.physics.t < loop.t_end:
        frame = loop.tick()
        label = mode_label(frame.mode, frame.submode)
        if frame.t >= next_print or label != last_mode:
            rpm = frame.wheel_speeds * 60.0 / (2.0 * np.pi)
            why = frame.mode_reason if label != last_mode else ""
            print(f"{frame.t:7.0f} {label:>14} "
                  f"{np.degrees(frame.pointing_error_rad):9.2f} "
                  f"{np.degrees(frame.panel_sun_angle_rad):9.2f} "
                  f"{np.degrees(frame.patch_station_angle_rad):9.2f} "
                  f"{np.array2string(rpm, precision=0, floatmode='fixed'):>24}  {why}")
            if frame.t >= next_print:
                next_print += print_every_s
            last_mode = label


def main(argv: Optional[list[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="SHAMROCK banquet demo")
    parser.add_argument("--preset", choices=list(PRESETS), default="normal",
                        help="normal (default), detumble, operational, or pass")
    parser.add_argument("--duration", type=float, default=DEFAULT_DURATION_S,
                        help="pass preset: on-screen length of the segment [s]")
    parser.add_argument("--headless", action="store_true",
                        help="no window; print a text summary")
    parser.add_argument("--size", default="1280x720", help="window size, e.g. 1920x1080")
    parser.add_argument("--fullscreen", action="store_true", help="fill the screen")
    parser.add_argument("--theme", choices=["dark", "light"], default="dark", help="console colors")
    parser.add_argument("--screenshot", metavar="PATH",
                        help="save one frame to PATH and exit (for checking the look)")
    parser.add_argument("--screenshot-t", type=float, metavar="SIM_S",
                        help="sim time of the screenshot frame (default: mid-pass)")
    args = parser.parse_args(argv)
    if args.headless:
        run_headless(args.duration, preset=args.preset)
        return

    from tools.demo.display import parse_size, run_window  # needs pygame / PyOpenGL

    warp = warp_for_duration(args.duration)
    run_window(DemoLoop(preset=args.preset), warp, parse_size(args.size), args.fullscreen,
               screenshot=args.screenshot, screenshot_t=args.screenshot_t, theme=args.theme)


if __name__ == "__main__":
    main()
