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
    sensor shims -> condition_sun -> StateEstimate
      -> mode script (ModeCommand + sun_target / ground_target)
      -> Controller.step -> allocate_wheel_torque -> DemoPhysics.step

Storyline (sim time, from DemoScenario): random start attitude -> acquire the
sun -> sun point -> ground point while the station is visible (pass around
t = 370..830 s) -> slew back to the sun. The segment then restarts.

Run from the repo root:
    python -m tools.demo.run_demo --duration 70              # window (Esc quits)
    python -m tools.demo.run_demo --duration 70 --fullscreen
    python -m tools.demo.run_demo --headless --duration 70   # text only

The window needs (demo-only, not in requirements.txt):
    .venv/bin/pip install pygame PyOpenGL pyquaternion matplotlib
"""
from __future__ import annotations

import argparse
import warnings
from dataclasses import dataclass
from typing import Optional

import numpy as np

from cloversat.config.demo_profile import build_demo_config
from cloversat.config.estimation_params import EstimationParams
from cloversat.control.controller import Controller
from cloversat.control.ground_target import ground_target
from cloversat.control.sun_target import sun_target
from cloversat.control.wheel_allocation import allocate_wheel_torque
from cloversat.datatypes.command_types import Mode, ModeCommand, SubMode
from cloversat.datatypes.state_types import AttitudeTarget, StateEstimate
from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.estimation.sun_conditioning import condition_sun
from cloversat.geometry.quaternion import error_quaternion, rotate_vector, unit

from tools.demo.inputs import DemoInputs, DemoScenario
from tools.demo.physics import DemoPhysics
from tools.demo.sensors import DemoGps, DemoGyro, DemoSunSensor, fix_to_eci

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


def _angle(a: Vec3, b: Vec3) -> float:
    return float(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))


def _quat_angle(q_a: Quat, q_b: Quat) -> float:
    return 2.0 * float(np.arccos(np.clip(abs(error_quaternion(q_a, q_b)[0]), 0.0, 1.0)))


class DemoLoop:
    """The banquet demo's closed loop. Call ``advance`` once per display frame."""

    def __init__(self, seed: int = 0, t_start: float = T_START_S, t_end: float = T_END_S) -> None:
        self.seed = seed
        self.t_start = t_start
        self.t_end = t_end
        self.config = build_demo_config()
        self.estimation_params = EstimationParams()
        self.reset()

    def reset(self) -> None:
        """Start the segment again from the same random attitude (repeatable)."""
        sc = self.config.spacecraft
        rng = np.random.default_rng(self.seed)
        q0 = unit(rng.normal(size=4))  # random start attitude, so the sun acquisition is visible

        self.inputs = DemoInputs(DemoScenario(seed=self.seed))
        self.physics = DemoPhysics(
            inertia_body=sc.inertia_body,
            wheel_inertia=sc.wheels[0].spin_axis_inertia,
            wheel_matrix=sc.wheel_matrix,
            wheel_max_speed=sc.wheels[0].max_speed,
            q0=q0,
        )
        self.physics.t = self.t_start
        self.gyro = DemoGyro(self.physics, self.inputs)
        self.gps = DemoGps(self.physics, self.inputs)
        self.sun_sensor = DemoSunSensor(self.physics, self.inputs)
        for sensor in (self.gyro, self.gps, self.sun_sensor):
            sensor.init()
        self.controller = Controller(self.config.control, sc)
        self.last_frame: Optional[Frame] = None

    # ---- One tick ----

    def _estimate(self) -> tuple[StateEstimate, Optional[Vec3]]:
        """Read the sensor shims into a StateEstimate, plus the conditioned sun vector."""
        attitude = self.gyro.read_attitude()
        rate = self.gyro.read_gyro()
        gps = self.gps.read_gps()
        r_eci, v_eci = fix_to_eci(gps.value, gps.t)

        sun = condition_sun(
            self.sun_sensor.read_sun(),
            intensity=self.sun_sensor.read_sun_channels().value[0],
            in_eclipse=False,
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
            in_eclipse=False,
            attitude_valid=attitude.valid,
            rates_valid=rate.valid,
            orbit_valid=gps.valid,
            wheels_valid=True,
        )
        return estimate, (sun.value if sun.valid else None)

    def _mode_command(self, estimate: StateEstimate, s_body_measured: Optional[Vec3]) -> ModeCommand:
        """Demo mode script: ground point while the station is visible, else sun point."""
        sc = self.config.spacecraft
        sun_eci = self.inputs.sun_eci()
        view = self.inputs.station_view(estimate.r_eci, estimate.v_eci, estimate.t)

        target: AttitudeTarget
        if view.visible:
            submode = SubMode.GROUND_POINT
            # Comm patch tracks the station; roll keeps the solar panel toward the sun.
            target = ground_target(
                station_dir_eci=view.direction_eci,
                station_rate_eci=view.rate_eci,
                comm_patch_normal_body=sc.comm_patch_normal_body,
                secondary_body=sc.panel_normal_body,
                secondary_eci=sun_eci,
            )
        else:
            submode = SubMode.SUN_POINT
            target = sun_target(
                s_eci=sun_eci,
                r_eci=estimate.r_eci,
                panel_normal_body=sc.panel_normal_body,
                patch_normal_body=sc.comm_patch_normal_body,
                q=estimate.q,
                s_body_measured=s_body_measured,
            )
        return ModeCommand(mode=Mode.OPERATIONAL, submode=submode, target=target)

    def tick(self) -> Frame:
        """Run one control tick and one physics step of ``DT_S``."""
        sc = self.config.spacecraft
        estimate, s_body_measured = self._estimate()
        command = self._mode_command(estimate, s_body_measured)

        actuator = self.controller.step(command, estimate, B_body=np.zeros(3))
        wheel_torques = allocate_wheel_torque(
            actuator.wheel_torque_body, sc.wheel_matrix, self.config.control.max_wheel_torque
        )
        self.physics.step(wheel_torques, DT_S)

        # Truth-side numbers for the display (flight code never sees these).
        q_true = self.physics.q
        r_true, v_true = self.inputs.orbit_truth(self.physics.t)
        view_true = self.inputs.station_view(r_true, v_true, self.physics.t)
        sun_body = rotate_vector(q_true, self.inputs.sun_eci())
        station_body = rotate_vector(q_true, view_true.direction_eci)

        self.last_frame = Frame(
            t=self.physics.t,
            submode=command.submode,
            q_true=q_true.copy(),
            q_target=command.target.q_target.copy(),
            omega_body=self.physics.omega_body.copy(),
            wheel_speeds=self.physics.wheel_speeds.copy(),
            wheel_torques=wheel_torques,
            sun_body=sun_body,
            station_body=station_body,
            station_visible=view_true.visible,
            pointing_error_rad=_quat_angle(q_true, command.target.q_target),
            panel_sun_angle_rad=_angle(sc.panel_normal_body, sun_body),
            patch_station_angle_rad=_angle(sc.comm_patch_normal_body, station_body),
        )
        return self.last_frame

    def advance(self, sim_seconds: float) -> Frame:
        """Run enough ticks to cover ``sim_seconds``; restart at the end of the segment."""
        steps = max(1, int(round(sim_seconds / DT_S)))
        frame = self.last_frame
        for _ in range(steps):
            if self.physics.t >= self.t_end:
                self.reset()
            frame = self.tick()
        return frame


def run_headless(duration_s: float, print_every_s: float = 25.0) -> None:
    """Run the segment once as fast as possible and print a summary line periodically."""
    warp = warp_for_duration(duration_s)
    loop = DemoLoop()
    print(f"Segment {T_START_S:.0f}-{T_END_S:.0f} s sim time, "
          f"{duration_s:.0f} s on screen -> {warp:.1f}x speed-up")
    print(f"{'t [s]':>7} {'mode':>13} {'err [deg]':>9} {'panel-sun':>9} {'patch-stn':>9} "
          f"{'wheels [RPM]':>24}")
    next_print = T_START_S
    while loop.physics.t < T_END_S:
        frame = loop.tick()
        if frame.t >= next_print:
            rpm = frame.wheel_speeds * 60.0 / (2.0 * np.pi)
            print(f"{frame.t:7.0f} {frame.submode.value:>13} "
                  f"{np.degrees(frame.pointing_error_rad):9.2f} "
                  f"{np.degrees(frame.panel_sun_angle_rad):9.2f} "
                  f"{np.degrees(frame.patch_station_angle_rad):9.2f} "
                  f"{np.array2string(rpm, precision=0, floatmode='fixed'):>24}")
            next_print += print_every_s


def main(argv: Optional[list[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="CloverSat banquet demo")
    parser.add_argument("--duration", type=float, default=DEFAULT_DURATION_S,
                        help="on-screen length of the whole storyline [s]")
    parser.add_argument("--headless", action="store_true",
                        help="no window; print a text summary")
    parser.add_argument("--size", default="1280x720", help="window size, e.g. 1920x1080")
    parser.add_argument("--fullscreen", action="store_true", help="fill the screen")
    parser.add_argument("--screenshot", metavar="PATH",
                        help="save one frame to PATH and exit (for checking the look)")
    parser.add_argument("--screenshot-t", type=float, metavar="SIM_S",
                        help="sim time of the screenshot frame (default: mid-pass)")
    args = parser.parse_args(argv)
    if args.headless:
        run_headless(args.duration)
        return

    from tools.demo.display import parse_size, run_window  # needs pygame / PyOpenGL

    warp = warp_for_duration(args.duration)
    run_window(DemoLoop(), warp, parse_size(args.size), args.fullscreen,
               screenshot=args.screenshot, screenshot_t=args.screenshot_t)


if __name__ == "__main__":
    main()
