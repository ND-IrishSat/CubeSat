"""Banquet demo: sensor shims behind the real device interfaces.

Purpose:  Let the demo loop read its sensors the way flight code reads real
          hardware: ``read_gyro()``, ``read_gps()``, ``read_sun()``, each
          returning a timestamped ``Sample``.
Inputs:   True state from ``tools/demo/physics.DemoPhysics``; orbit, sun and
          noise from ``tools/demo/inputs.DemoInputs``.
Outputs:  ``DemoGyro`` (GyroInterface, plus a VN-100-style ``read_attitude``),
          ``DemoGps`` (GpsInterface), ``DemoSunSensor`` (SunSensorInterface),
          and ``fix_to_eci`` to turn a GPS fix back into ECI.
Status:   [NEW] demo-only, not flight code
Port from: none. Same idea as devices/sim/gyro_sim.py (detumble branch), but
           readings are computed live from the physics instead of read from a CSV,
           because the demo is closed-loop.

Stand-ins: the sun sensor sees the sun in every direction, there is no eclipse,
and its single intensity channel always reads 1.0. ECEF <-> ECI uses the same
simple Earth rotation as ``inputs.py`` (angle = OMEGA_EARTH * t).
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.sample_types import Sample, SelfTestResult
from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.devices.interfaces.gps_interface import GpsFix, GpsInterface
from cloversat.devices.interfaces.gyro_interface import GyroInterface
from cloversat.devices.interfaces.sun_sensor_interface import SunSensorInterface
from cloversat.geometry.geometry_constants import OMEGA_EARTH
from cloversat.geometry.quaternion import rotate_vector

from tools.demo.inputs import DemoInputs
from tools.demo.physics import DemoPhysics

_EARTH_RATE = np.array([0.0, 0.0, OMEGA_EARTH])


def _earth_rotation(t: float) -> np.ndarray:
    """ECEF -> ECI rotation matrix at sim time ``t`` (frames aligned at t = 0)."""
    angle = OMEGA_EARTH * t
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def fix_to_eci(fix: GpsFix, t: float) -> tuple[Vec3, Vec3]:
    """Convert a GPS fix (ECEF) to ECI position [m] and velocity [m/s]."""
    rot = _earth_rotation(t)
    r_eci = rot @ fix.r_ecef
    v_eci = rot @ (fix.v_ecef + np.cross(_EARTH_RATE, fix.r_ecef))
    return r_eci, v_eci


class DemoGyro(GyroInterface):
    """IMU stand-in: noisy body rate, plus noisy attitude like the VN-100 reports."""

    def __init__(self, physics: DemoPhysics, inputs: DemoInputs) -> None:
        self._physics = physics
        self._inputs = inputs

    def init(self) -> None:
        """Nothing to bring up."""

    def self_test(self) -> SelfTestResult:
        """Always passes."""
        return SelfTestResult(passed=True, detail="demo gyro")

    def read_gyro(self) -> Sample[Vec3]:
        """Noisy body rate [rad/s]."""
        omega = self._inputs.noisy_gyro(self._physics.omega_body)
        return Sample(value=omega, t=self._physics.t, valid=True)

    def read_attitude(self) -> Sample[Quat]:
        """Noisy attitude [w, x, y, z], inertial -> body (the demo's "fake heading")."""
        q = self._inputs.noisy_attitude(self._physics.q)
        return Sample(value=q, t=self._physics.t, valid=True)


class DemoGps(GpsInterface):
    """GPS stand-in: noisy orbit position and velocity as an ECEF fix."""

    def __init__(self, physics: DemoPhysics, inputs: DemoInputs) -> None:
        self._physics = physics
        self._inputs = inputs

    def init(self) -> None:
        """Nothing to bring up."""

    def self_test(self) -> SelfTestResult:
        """Always passes."""
        return SelfTestResult(passed=True, detail="demo gps")

    def read_gps(self) -> Sample[GpsFix]:
        """Latest fix, ECEF."""
        t = self._physics.t
        r_eci, v_eci = self._inputs.gps(t)
        rot_t = _earth_rotation(t).T
        r_ecef = rot_t @ r_eci
        v_ecef = rot_t @ v_eci - np.cross(_EARTH_RATE, r_ecef)
        fix = GpsFix(r_ecef=r_ecef, v_ecef=v_ecef, gps_time=t, fix_quality=1, num_sats=8)
        return Sample(value=fix, t=t, valid=True)


class DemoSunSensor(SunSensorInterface):
    """Sun sensor stand-in: true sun direction in body, with direction noise."""

    def __init__(self, physics: DemoPhysics, inputs: DemoInputs) -> None:
        self._physics = physics
        self._inputs = inputs

    def init(self) -> None:
        """Nothing to bring up."""

    def self_test(self) -> SelfTestResult:
        """Always passes."""
        return SelfTestResult(passed=True, detail="demo sun sensor")

    def read_sun(self) -> Sample[Vec3]:
        """Sun unit vector, body frame (noise the same size as the attitude noise)."""
        # A slightly wrong attitude gives a slightly wrong direction: reuse that noise.
        q_noisy = self._inputs.noisy_attitude(self._physics.q)
        s_body = rotate_vector(q_noisy, self._inputs.sun_eci())
        return Sample(value=s_body / np.linalg.norm(s_body), t=self._physics.t, valid=True)

    def read_sun_channels(self) -> Sample[list[float]]:
        """One fake intensity channel, always 1.0 (no eclipse in the demo)."""
        return Sample(value=[1.0], t=self._physics.t, valid=True)
