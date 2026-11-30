"""Banquet demo: sensor shims behind the real device interfaces.

Purpose:  Let the demo loop read its sensors the way flight code reads real
          hardware: ``read_gyro()``, ``read_gps()``, ``read_sun()``, each
          returning a timestamped ``Sample``.
Inputs:   True state from ``tools/demo/physics.DemoPhysics``; orbit, sun and
          noise from ``tools/demo/inputs.DemoInputs``.
Outputs:  ``DemoGyro`` (GyroInterface, plus a VN-100-style ``read_attitude``),
          ``DemoGps`` (GpsInterface), ``DemoSunSensor`` (SunSensorInterface),
          ``DemoMagnetometer`` (MagInterface),
          and ``fix_to_eci`` to turn a GPS fix back into ECI.
Status:   [NEW] demo-only, not flight code
Port from: none. Same idea as devices/sim/gyro_sim.py (detumble branch), but
           readings are computed live from the physics instead of read from a CSV,
           because the demo is closed-loop.

Stand-ins: the sun sensor sees the sun in every direction (no field-of-view
limit yet), and reads nothing in eclipse (real-world mode only). The GPS
receiver, when given its antenna (``gps_patch_normal_body`` and
``half_fov``), only tracks with zenith inside that cone, and needs a time to
first fix (TTFF) of continuous sky after losing lock; without an antenna it
always has a fix (the original behavior). The TTFF is drawn per acquisition
and depends on how recently the receiver last had a fix (see ``TTFF_S``):
a hot start (recent ephemeris) is tens of seconds, a warm start a few
minutes, a cold start (never locked) up to about 15 minutes. ECEF <-> ECI uses the
Earth rotation angle from ``inputs.py``.
"""
from __future__ import annotations

from typing import Optional

import numpy as np

from cloversat.datatypes.sample_types import Sample, SelfTestResult
from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.devices.interfaces.gps_interface import GpsFix, GpsInterface
from cloversat.devices.interfaces.gyro_interface import GyroInterface
from cloversat.devices.interfaces.mag_interface import MagInterface
from cloversat.devices.interfaces.sun_sensor_interface import SunSensorInterface
from cloversat.geometry.geometry_constants import OMEGA_EARTH
from cloversat.estimation.antenna_model import off_boresight_angle
from cloversat.geometry.quaternion import rotate_vector
from cloversat.geometry.vector_math import cross

from tools.demo.inputs import DemoInputs
from tools.demo.physics import DemoPhysics

_EARTH_RATE = np.array([0.0, 0.0, OMEGA_EARTH])


def _earth_rotation(t: float, angle: Optional[float] = None) -> np.ndarray:
    """ECEF -> ECI rotation matrix at sim time ``t``; ``angle`` overrides OMEGA_EARTH * t."""
    angle = OMEGA_EARTH * t if angle is None else angle
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def fix_to_eci(fix: GpsFix, t: float, earth_angle: Optional[float] = None) -> tuple[Vec3, Vec3]:
    """Convert a GPS fix (ECEF) to ECI position [m] and velocity [m/s].

    ``earth_angle`` is the ECEF -> ECI rotation at ``t`` (``DemoInputs.earth_angle``);
    omitted, it is OMEGA_EARTH * t (simple mode).
    """
    rot = _earth_rotation(t, earth_angle)
    r_eci = rot @ fix.r_ecef
    v_eci = rot @ (fix.v_ecef + cross(_EARTH_RATE, fix.r_ecef))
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


TTFF_S = {
    "hot": (15.0, 45.0),
    "warm": (60.0, 240.0),
    "cold": (300.0, 900.0),
}
"""Time to first fix [s], (low, high) of a uniform draw, by start type. Placeholder
LEO figures: hot = last fix within ``HOT_START_S`` (ephemeris still good),
warm = an older fix (almanac only), cold = no fix yet this power-up."""
HOT_START_S = 4.0 * 3600.0
"""A fix this recent [s] gives a hot start (GPS ephemeris is good for about 4 h)."""


class DemoGps(GpsInterface):
    """GPS stand-in: noisy orbit position and velocity as an ECEF fix."""

    def __init__(
        self,
        physics: DemoPhysics,
        inputs: DemoInputs,
        gps_patch_normal_body: Optional[Vec3] = None,
        half_fov: Optional[float] = None,
        ttff_s: Optional[float] = None,
    ) -> None:
        """``ttff_s`` fixes the time to first fix [s]; None draws it per acquisition (``TTFF_S``)."""
        self._physics = physics
        self._inputs = inputs
        self._patch = None if gps_patch_normal_body is None else np.asarray(gps_patch_normal_body, dtype=np.float64)
        self._half_fov = half_fov
        self._ttff_fixed = ttff_s
        self._rng = np.random.default_rng([inputs.scenario.seed, 2])  # own stream: the other draws stay as they were
        self._sky_since: Optional[float] = None
        self._last_lock_t: Optional[float] = None
        self.ttff_s: Optional[float] = None  # the current acquisition's time to fix
        self.start_type: Optional[str] = None
        self.locked = self._patch is None

    def off_zenith(self) -> Optional[float]:
        """Angle from the GPS patch boresight to zenith [rad], or None without an antenna model."""
        if self._patch is None:
            return None
        r_eci, _ = self._inputs.orbit_truth(self._physics.t)
        return off_boresight_angle(self._physics.q, self._patch, r_eci)

    def _update_lock(self, t: float) -> None:
        if self._patch is None:
            return
        if self.off_zenith() > self._half_fov:
            if self.locked:
                self._last_lock_t = t
            self._sky_since, self.locked = None, False
            return
        if self.locked:
            self._last_lock_t = t
            return
        if self._sky_since is None:
            # Sky again: a new acquisition, its time depending on the last fix.
            self._sky_since = t
            if self._last_lock_t is None:
                self.start_type = "cold"
            elif t - self._last_lock_t <= HOT_START_S:
                self.start_type = "hot"
            else:
                self.start_type = "warm"
            low, high = TTFF_S[self.start_type]
            self.ttff_s = self._ttff_fixed if self._ttff_fixed is not None else float(self._rng.uniform(low, high))
        if t - self._sky_since >= self.ttff_s:
            self.locked = True
            self._last_lock_t = t

    def init(self) -> None:
        """Nothing to bring up."""

    def self_test(self) -> SelfTestResult:
        """Always passes."""
        return SelfTestResult(passed=True, detail="demo gps")

    def read_gps(self) -> Sample[GpsFix]:
        """Latest fix, ECEF; ``valid`` False (no fix) while the receiver is not locked."""
        t = self._physics.t
        self._update_lock(t)
        if not self.locked:
            empty = GpsFix(r_ecef=np.zeros(3), v_ecef=np.zeros(3), gps_time=t, fix_quality=0, num_sats=0)
            return Sample(value=empty, t=t, valid=False)
        r_eci, v_eci = self._inputs.gps(t)
        rot_t = _earth_rotation(t, self._inputs.earth_angle(t)).T
        r_ecef = rot_t @ r_eci
        v_ecef = rot_t @ v_eci - cross(_EARTH_RATE, r_ecef)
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
        t = self._physics.t
        q_noisy = self._inputs.noisy_attitude(self._physics.q)
        s_body = rotate_vector(q_noisy, self._inputs.sun_eci(t))
        return Sample(value=s_body / np.linalg.norm(s_body), t=t, valid=not self._dark())

    def read_sun_channels(self) -> Sample[list[float]]:
        """One intensity channel: 1.0 in sunlight, 0.0 in eclipse."""
        return Sample(value=[0.0 if self._dark() else 1.0], t=self._physics.t, valid=True)

    def _dark(self) -> bool:
        t = self._physics.t
        r_eci, _ = self._inputs.orbit_truth(t)
        return self._inputs.in_eclipse(t, r_eci)


class DemoMagnetometer(MagInterface):
    """Magnetometer stand-in: true field in body frame, with white noise [T]."""

    def __init__(self, physics: DemoPhysics, inputs: DemoInputs) -> None:
        self._physics = physics
        self._inputs = inputs

    def init(self) -> None:
        """Nothing to bring up."""

    def self_test(self) -> SelfTestResult:
        """Always passes."""
        return SelfTestResult(passed=True, detail="demo magnetometer")

    def read_mag(self) -> Sample[Vec3]:
        """Field ``B_body`` [T] at the true position and attitude, plus noise."""
        t = self._physics.t
        r_eci, _ = self._inputs.orbit_truth(t)
        b_body = rotate_vector(self._physics.q, self._inputs.mag_field_eci(t, r_eci))
        return Sample(value=self._inputs.noisy_mag(b_body), t=t, valid=True)
