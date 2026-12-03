"""Live B-cross detumble preview on the real VN-100. Not flight code.

Spin the board by hand. Using the real gyro (omega) and magnetometer (B), the
team's B-cross law (cloversat/control/bcross_law.py) computes the magnetorquer
dipole m it WOULD command, and the torque that dipole would make: tau = m x B.
Nothing is actuated; this only shows the command.

What to look for:
    - YELLOW arrow (Earth's field) stays put in the room while the board turns:
      the magnetometer and the attitude agree.
    - ORANGE torque arrow points against the CYAN spin arrow: the law damps the spin.
    - "Dampable" bar: magnetic torque is always perpendicular to B, so only the part
      of the spin perpendicular to B can be removed. Indoors B points mostly DOWN:
          spin flat on the table (about vertical)  -> small bar, weak torque
          roll / flip it (about a horizontal axis)  -> full bar, strong torque

Run from the repo root:
    python tools\\hil\\vn100_detumble.py --port COM5
    python tools\\hil\\vn100_detumble.py --replay logs\\vn100\\<file>.csv     (no hardware, loops)
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Optional

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtWidgets

from cloversat.control.bcross_law import bcross_dipole

sys.path.insert(0, str(Path(__file__).resolve().parent))      # reuse the UKF viewer's pieces
from vn100_ukf import normalize, quat_multiply, quat_to_matrix  # noqa: E402
from vn100_ukf_live import (C_SCREEN, INVERT, ReplayImu, conj,  # noqa: E402
                            make_axes, make_board, to_transform)

# ---- demo numbers (NOT flight values: those are open question OQ-4) ----
GAIN = 5e-6          # k [kg*m^2/s], picked so hand spins give realistic dipoles
M_MAX = 0.2          # [A*m^2] typical CubeSat torque rod limit; bigger commands are scaled down
SPIN_MIN_DPS = 15.0  # below this we call it "not spinning" (gyro noise + bias)

HISTORY = 450        # plot points (~15 s at 30 Hz)
GUI_PERIOD_MS = 33
ARROW_SCALE = 1.2    # screen length per rad/s for the spin / torque arrows
ARROW_MAX = 4.5      # longest arrow drawn


# ======================= the physics (pure function, easy to test) =======================
def detumble_terms(omega: np.ndarray, B: np.ndarray, gain: float = GAIN,
                   m_max: float = M_MAX) -> dict:
    """Everything the screen shows, from one gyro + mag sample (body frame, SI).

    tau = m x B works out to  -k * omega_perp  (omega_perp = spin part perpendicular
    to B), so tau . omega = -k |omega_perp|^2 <= 0: it can only slow the spin.
    """
    m = np.asarray(bcross_dipole(omega, B, gain), dtype=float)
    saturated = False
    m_norm = float(np.linalg.norm(m))
    if m_norm > m_max:                      # real rods can't exceed m_max: shrink, keep direction
        m *= m_max / m_norm
        saturated = True
    tau = np.cross(m, B)

    w = float(np.linalg.norm(omega))
    b_hat = normalize(B)
    omega_perp = omega - b_hat * float(omega @ b_hat)
    return {
        "m": m,
        "tau": tau,
        "saturated": saturated,
        "spin_dps": np.degrees(w),
        "dampable": float(np.linalg.norm(omega_perp)) / w if w > 0 else 0.0,
        "angle_wB": float(np.degrees(np.arccos(np.clip(omega @ b_hat / w, -1, 1)))) if w > 0 else 0.0,
        "opposes": float(tau @ omega) < 0.0,
    }


# ======================= 3D arrow =======================
def _rot_z_to(d: np.ndarray) -> np.ndarray:
    """Rotation matrix turning +z onto the unit vector d."""
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(z, d), float(z @ d)
    if c < -0.9999:
        return np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


class Arrow:
    """Line + cone. set(vec) takes a vector already in screen coordinates."""

    HEAD = 0.45

    def __init__(self, view: gl.GLViewWidget, rgba) -> None:
        self.line = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=rgba, width=5, antialias=True)
        md = gl.MeshData.cylinder(rows=1, cols=16, radius=[0.22, 0.0], length=self.HEAD)
        self.head = gl.GLMeshItem(meshdata=md, smooth=True, color=rgba, shader="shaded")
        view.addItem(self.line)
        view.addItem(self.head)

    def set(self, vec: Optional[np.ndarray]) -> None:
        L = 0.0 if vec is None else float(np.linalg.norm(vec))
        if L < 0.05:
            self.line.setVisible(False)
            self.head.setVisible(False)
            return
        d = vec / L
        L = min(L, ARROW_MAX)
        base = d * max(L - self.HEAD, 0.0)
        self.line.setData(pos=np.array([[0.0, 0.0, 0.0], base]))
        self.head.setTransform(to_transform(_rot_z_to(d), base))
        self.line.setVisible(True)
        self.head.setVisible(True)


# ======================= background reader =======================
class Poller:
    """Reads the IMU nonstop in a thread and keeps the newest sample. Replays loop."""

    def __init__(self, imu) -> None:
        self.imu = imu
        self.error: Optional[str] = None
        self._lock = threading.Lock()
        self._latest = None
        self._count = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                try:
                    q = self.imu.read_attitude()
                except RuntimeError as e:
                    if "replay finished" in str(e):
                        self.imu.init()                # start the recording again
                        continue
                    raise
                gyro, mag, accel = self.imu.read_all()
                with self._lock:
                    self._latest = (q, gyro, mag)
                    self._count += 1
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"

    def get(self):
        with self._lock:
            return self._latest, self._count

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.imu.close()


# ======================= window =======================
def big_label(text: str, size: int, color: str = "") -> QtWidgets.QLabel:
    lbl = QtWidgets.QLabel(text)
    lbl.setStyleSheet(f"font-size: {size}px; font-weight: bold; {f'color: {color};' if color else ''}")
    return lbl


class Viewer(QtWidgets.QWidget):
    def __init__(self, poller: Poller, title: str) -> None:
        super().__init__()
        self.setWindowTitle(title)
        self.poller = poller
        self.last_count = 0
        self.q0: Optional[np.ndarray] = None          # pose shown as "level"
        self.t_start: Optional[float] = None

        # ---- left: legend + 3D ----
        left = QtWidgets.QVBoxLayout()
        legend = QtWidgets.QLabel(
            "<span style='color:#e6c619'>■ Earth's field B</span> &nbsp; "
            "<span style='color:#19c8e6'>■ spin ω</span> &nbsp; "
            "<span style='color:#d24fd2'>■ commanded dipole m</span> &nbsp; "
            "<span style='color:#ff8c1a'>■ torque τ = m × B</span>")
        legend.setStyleSheet("font-size: 15px; font-weight: bold;")
        left.addWidget(legend)
        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=13, elevation=18, azimuth=-60)
        grid = gl.GLGridItem()
        grid.setSize(14, 14)
        grid.translate(0, 0, -2.5)
        self.view.addItem(grid)
        self.board = make_board([0.55, 0.55, 0.58, 0.35])
        self.axes = make_axes(1.6)
        for item in [self.board, *self.axes]:
            self.view.addItem(item)
        self.arrow_B = Arrow(self.view, (0.9, 0.78, 0.1, 1))
        self.arrow_w = Arrow(self.view, (0.1, 0.78, 0.9, 1))
        self.arrow_m = Arrow(self.view, (0.82, 0.31, 0.82, 1))
        self.arrow_t = Arrow(self.view, (1.0, 0.55, 0.1, 1))
        left.addWidget(self.view, 1)

        # ---- right: verdict, readouts, bar, plots ----
        right = QtWidgets.QVBoxLayout()
        self.verdict = big_label("waiting for data...", 30, "gray")
        right.addWidget(self.verdict)
        self.status = QtWidgets.QLabel("")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("font-size: 13px; color: gray;")
        right.addWidget(self.status)

        readouts = QtWidgets.QGridLayout()
        self.values: dict[str, QtWidgets.QLabel] = {}
        names = ["Spin |ω|", "|B|", "Angle ω↔B", "Dipole |m|", "Torque |τ|", "Gain k"]
        for i, name in enumerate(names):
            t = QtWidgets.QLabel(name)
            t.setStyleSheet("color: gray;")
            v = big_label("--", 18)
            readouts.addWidget(t, (i // 3) * 2, i % 3)
            readouts.addWidget(v, (i // 3) * 2 + 1, i % 3)
            self.values[name] = v
        self.values["Gain k"].setText(f"{GAIN:.0e}")
        right.addLayout(readouts)

        right.addWidget(QtWidgets.QLabel("Dampable part of the spin (perpendicular to B):"))
        self.bar = QtWidgets.QProgressBar()
        self.bar.setRange(0, 100)
        self.bar.setFormat("%p %")
        self.bar.setStyleSheet("QProgressBar {height: 28px; font-size: 16px; font-weight: bold;}")
        right.addWidget(self.bar)

        self.t_buf: deque = deque(maxlen=HISTORY)
        self.bufs = {k: deque(maxlen=HISTORY) for k in ("spin", "perp", "tau")}
        pw = pg.PlotWidget(title="Spin rate [deg/s]")
        pw.addLegend()
        self.c_spin = pw.plot(pen=pg.mkPen("c", width=2), name="total spin |ω|")
        self.c_perp = pw.plot(pen=pg.mkPen((255, 140, 26), width=2), name="dampable part |ω⊥|")
        right.addWidget(pw)
        pw = pg.PlotWidget(title="Commanded torque |τ| [µN·m]")
        self.c_tau = pw.plot(pen=pg.mkPen((255, 140, 26), width=2))
        right.addWidget(pw)

        rezero = QtWidgets.QPushButton("Set current pose as level")
        rezero.clicked.connect(self.rezero)
        right.addWidget(rezero)

        layout = QtWidgets.QHBoxLayout(self)
        layout.addLayout(left, 3)
        layout.addLayout(right, 2)
        self.resize(1500, 850)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_view)
        self.timer.start(GUI_PERIOD_MS)

    def rezero(self) -> None:
        self.q0 = None

    def update_view(self) -> None:
        if self.poller.error:
            self.verdict.setText("SOURCE STOPPED")
            self.status.setText(self.poller.error)
            return
        latest, count = self.poller.get()
        if latest is None or count == self.last_count:
            return
        self.last_count = count
        q, gyro, mag = latest
        if not (q.valid and gyro.valid and mag.valid):
            return

        # ---- board pose relative to the starting pose (same convention as the UKF viewer)
        if self.q0 is None:
            self.q0 = normalize(q.value)
        R = quat_to_matrix(quat_multiply(conj(self.q0), normalize(q.value)))
        if INVERT:
            R = R.T
        T = to_transform(C_SCREEN @ R @ C_SCREEN)
        self.board.setTransform(T)
        for a in self.axes:
            a.setTransform(T)

        def to_screen(v_body: np.ndarray) -> np.ndarray:
            return C_SCREEN @ R @ v_body

        omega, B = np.asarray(gyro.value, float), np.asarray(mag.value, float)
        d = detumble_terms(omega, B)
        spinning = d["spin_dps"] >= SPIN_MIN_DPS

        # ---- arrows. omega and tau/k share a scale: tau/k = -omega_perp exactly.
        self.arrow_B.set(to_screen(normalize(B)) * 3.0)
        self.arrow_w.set(to_screen(omega) * ARROW_SCALE if spinning else None)
        if spinning:
            m_dir = normalize(d["m"]) if np.linalg.norm(d["m"]) > 0 else np.zeros(3)
            self.arrow_m.set(to_screen(m_dir) * 2.0 * min(1.0, np.linalg.norm(d["m"]) / M_MAX + 0.15))
            self.arrow_t.set(to_screen(d["tau"] / GAIN) * ARROW_SCALE)
        else:
            self.arrow_m.set(None)
            self.arrow_t.set(None)

        # ---- verdict + numbers
        if not spinning:
            self.verdict.setText("Spin the board!")
            self.verdict.setStyleSheet("font-size: 30px; font-weight: bold; color: gray;")
        elif d["opposes"]:
            self.verdict.setText("✔ TORQUE OPPOSES SPIN")
            self.verdict.setStyleSheet("font-size: 30px; font-weight: bold; color: #2ca02c;")
        else:
            self.verdict.setText("✘ TORQUE ADDS TO SPIN")
            self.verdict.setStyleSheet("font-size: 30px; font-weight: bold; color: #d62728;")
        self.status.setText("dipole limited to M_MAX (saturated)" if d["saturated"] and spinning else
                            "Nothing is actuated: this is the command the law would send.")
        self.values["Spin |ω|"].setText(f"{d['spin_dps']:.0f}°/s")
        self.values["|B|"].setText(f"{np.linalg.norm(B) * 1e6:.1f} µT")
        self.values["Angle ω↔B"].setText(f"{d['angle_wB']:.0f}°" if spinning else "--")
        self.values["Dipole |m|"].setText(f"{np.linalg.norm(d['m']):.3f} A·m²" if spinning else "--")
        self.values["Torque |τ|"].setText(f"{np.linalg.norm(d['tau']) * 1e6:.2f} µN·m" if spinning else "--")
        self.bar.setValue(int(round(d["dampable"] * 100)) if spinning else 0)

        # ---- plots
        if self.t_start is None:
            self.t_start = gyro.t
        if gyro.t < self.t_start + (self.t_buf[-1] if self.t_buf else 0) - 1.0:   # replay looped
            self.t_start = gyro.t
            for b in [self.t_buf, *self.bufs.values()]:
                b.clear()
        self.t_buf.append(gyro.t - self.t_start)
        self.bufs["spin"].append(d["spin_dps"])
        self.bufs["perp"].append(d["spin_dps"] * d["dampable"])
        self.bufs["tau"].append(np.linalg.norm(d["tau"]) * 1e6)
        t = np.array(self.t_buf)
        self.c_spin.setData(t, np.array(self.bufs["spin"]))
        self.c_perp.setData(t, np.array(self.bufs["perp"]))
        self.c_tau.setData(t, np.array(self.bufs["tau"]))

    def closeEvent(self, event) -> None:
        self.timer.stop()
        self.poller.stop()
        super().closeEvent(event)


def main() -> int:
    ap = argparse.ArgumentParser(description="Live B-cross detumble preview on the VN-100.")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="live VN-100 on this port, e.g. COM5")
    src.add_argument("--replay", help="play back a CSV from vn100_record.py (loops)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (1 = real time)")
    args = ap.parse_args()

    if args.replay:
        imu = ReplayImu(args.replay, speed=args.speed)
    else:
        from cloversat.config.device_params import Vn100Params
        from cloversat.devices.hardware.vn100_driver import Vn100Driver
        imu = Vn100Driver(Vn100Params(port=args.port, baud=args.baud))
    try:
        imu.init()
    except Exception as e:
        print(f"Could not start the data source: {e}")
        return 1
    print(f"Source: {imu.model}")

    app = pg.mkQApp("VN-100 detumble preview")
    poller = Poller(imu)
    poller.start()
    win = Viewer(poller, f"B-cross detumble preview ({imu.model})")
    win.show()
    app.exec()
    return 0


if __name__ == "__main__":
    sys.exit(main())
