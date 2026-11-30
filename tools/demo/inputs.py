"""Banquet demo: fake inputs (orbit/GPS, sun, ground station, attitude, gyro).

Purpose:  Generate believable inputs for the banquet demo so the real pointing
          and control code can run without sensors or an estimator.
Inputs:   ``DemoScenario`` settings; true attitude and rate from the demo physics.
Outputs:  Orbit truth, noisy GPS, sun direction, station line of sight and
          visibility, noisy attitude and gyro readings. SI units, ECI frame.
Status:   [NEW] demo-only, not flight code
Port from: none

Two levels of realism, chosen by ``DemoScenario.epoch_utc``:

Real-world mode (``epoch_utc`` set; the normal, detumble and operational
presets): Earth turns from its real orientation at that UTC (GMST), the sun is
the real sun for that date (low-precision almanac) with cylindrical-shadow
eclipses, and the orbit is integrated with gravity plus J2 and runs for as
many orbits as the demo lasts. The first pass is still aimed at Notre Dame at
``pass_time_s``; later passes happen wherever the real orbit puts them.

Simple mode (``epoch_utc`` None, the default and the ``pass`` preset):
    - Circular two-body orbit, no J2. Aimed so the first pass goes straight
      over the station at ``pass_time_s``.
    - Spherical Earth, rotation angle = OMEGA_EARTH * t (ECI and ECEF aligned at t = 0).
    - Fixed sun direction (the real sun barely moves over a few-minute demo), no eclipse.
    - Magnetic field: a dipole tilted to the geomagnetic pole, turning with the
      Earth (about 20 to 50 uT in this orbit). Enough for detumble and momentum
      dumping; not IGRF.
    - Gaussian noise placeholders, not sensor specs.

Time ``t`` is physical sim time [s] from the start of the run; time warp is
applied by the demo loop, not here.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import math

import numpy as np

from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.geometry.geometry_constants import MU_EARTH, OMEGA_EARTH, R_EARTH
from cloversat.estimation.sun_model import sun_direction_eci
from cloversat.geometry.frames import gmst, utc_to_jd
from cloversat.geometry.geometry_constants import J2
from cloversat.geometry.quaternion import multiply, unit
from cloversat.geometry.vector_math import cross, dot3, norm3

DIPOLE_B0: float = 3.12e-5
"""Equatorial surface field of the dipole [T]."""

_POLE_LAT, _POLE_LON = np.radians(80.65), np.radians(-72.68)  # geomagnetic north pole (IGRF-13)
# The dipole moment points away from the geomagnetic north pole.
_MOMENT_ECEF = -np.array([np.cos(_POLE_LAT) * np.cos(_POLE_LON), np.cos(_POLE_LAT) * np.sin(_POLE_LON), np.sin(_POLE_LAT)])


@dataclass
class DemoScenario:
    """Settings for one demo run. Every value is a placeholder.

    Attributes:
        altitude_m: Circular orbit altitude [m].
        inclination_rad: Orbit inclination [rad]; must be >= station latitude.
        station_lat_rad: Ground station latitude [rad] (Notre Dame).
        station_lon_rad: Ground station longitude [rad] (Notre Dame).
        min_elevation_rad: Station sees the satellite above this elevation [rad].
        pass_time_s: Sim time of the overhead pass [s].
        sun_dir_eci: Fixed sun direction (normalized on use).
        gps_pos_noise_m: GPS position noise, 1-sigma per axis [m].
        gps_vel_noise_mps: GPS velocity noise, 1-sigma per axis [m/s].
        attitude_noise_rad: Attitude noise, 1-sigma per axis [rad].
        gyro_noise_radps: Gyro white noise, 1-sigma per axis [rad/s].
        seed: Random seed, so a run is repeatable.
        epoch_utc: UTC of sim time 0 [s since the Unix epoch] for real-world
            mode (real Earth orientation, real sun, eclipses, J2 orbit), or
            None for the simple fixed-sun, two-body demo.
    """

    altitude_m: float = 500e3
    inclination_rad: float = np.radians(51.6)
    station_lat_rad: float = np.radians(41.70)
    station_lon_rad: float = np.radians(-86.24)
    min_elevation_rad: float = np.radians(10.0)
    pass_time_s: float = 600.0
    sun_dir_eci: Vec3 = field(default_factory=lambda: np.array([-0.5, 0.8, 0.3]))
    gps_pos_noise_m: float = 10.0
    gps_vel_noise_mps: float = 0.1
    epoch_utc: Optional[float] = None
    mag_noise_t: float = 1.0e-7
    attitude_noise_rad: float = np.radians(0.5)
    gyro_noise_radps: float = 1e-4
    seed: Optional[int] = 0


@dataclass
class StationView:
    """Where the ground station is, seen from the satellite.

    Attributes:
        direction_eci: Unit vector satellite -> station.
        rate_eci: Angular rate of that line of sight [rad/s].
        elevation_rad: Satellite elevation seen from the station [rad].
        visible: ``elevation_rad`` is at or above the scenario minimum.
    """

    direction_eci: Vec3
    rate_eci: Vec3
    elevation_rad: float
    visible: bool


class DemoInputs:
    """Fake inputs for the banquet demo."""

    def __init__(self, scenario: Optional[DemoScenario] = None) -> None:
        self.scenario = scenario if scenario is not None else DemoScenario()
        s = self.scenario
        if np.sin(s.inclination_rad) < abs(np.sin(s.station_lat_rad)):
            raise ValueError("inclination must be at least the station latitude for an overhead pass")

        self.radius = R_EARTH + s.altitude_m
        self.mean_motion = np.sqrt(MU_EARTH / self.radius**3)  # [rad/s]
        self.period_s = 2.0 * np.pi / self.mean_motion
        self._rng = np.random.default_rng(s.seed)

        # Aim the orbit: at pass_time_s the satellite sits over the station.
        # Argument of latitude u where the ground track reaches the station's
        # latitude (ascending), then the RAAN that puts it at the station's
        # inertial longitude at that time.
        self.real_world = s.epoch_utc is not None
        self.theta0 = gmst(utc_to_jd(s.epoch_utc)) if self.real_world else 0.0
        i = s.inclination_rad
        u_pass = np.arcsin(np.sin(s.station_lat_rad) / np.sin(i))
        station_ra = s.station_lon_rad + self.earth_angle(s.pass_time_s)
        self.raan = station_ra - np.arctan2(np.cos(i) * np.sin(u_pass), np.cos(u_pass))
        self.u0 = u_pass - self.mean_motion * s.pass_time_s
        # Real-world mode: integrate from the aimed circular state with J2,
        # keeping states on a fixed grid so any time can be reached quickly.
        self._grid_dt = 10.0
        self._grid: list[np.ndarray] = []
        self._recent: dict[float, np.ndarray] = {}  # the same few times are asked for every tick
        self._sun_at: tuple[Optional[float], Optional[np.ndarray]] = (None, None)  # sun_eci for the last time asked
        if self.real_world:
            r0, v0 = self._circular(0.0)
            self._grid.append(np.concatenate((r0, v0)))
        self._sun_fixed = (
            sun_direction_eci(s.epoch_utc) if self.real_world else np.asarray(s.sun_dir_eci, dtype=np.float64)
        )

    # ---- Time and Earth rotation ----

    def earth_angle(self, t: float) -> float:
        """ECEF -> ECI rotation angle at sim time ``t`` [rad] (GMST in real-world mode)."""
        return self.theta0 + OMEGA_EARTH * t

    def utc(self, t: float) -> Optional[float]:
        """UTC at sim time ``t`` [s since the Unix epoch], or None in simple mode."""
        return None if self.scenario.epoch_utc is None else self.scenario.epoch_utc + t

    # ---- Orbit ----

    def orbit_truth(self, t: float) -> tuple[Vec3, Vec3]:
        """True position [m] and velocity [m/s], ECI."""
        if not self.real_world:
            return self._circular(t)
        if t < 0.0:
            raise ValueError("real-world orbit starts at t = 0")
        cached = self._recent.get(t)
        if cached is None:
            k = int(t // self._grid_dt)
            while len(self._grid) <= k:
                self._grid.append(_rk4_j2(self._grid[-1], self._grid_dt))
            cached = self._grid[k]
            rest = t - k * self._grid_dt
            if rest > 0.0:
                cached = _rk4_j2(cached, rest)
            if len(self._recent) > 16:
                self._recent.clear()
            self._recent[t] = cached
        return cached[:3].copy(), cached[3:].copy()

    def _circular(self, t: float) -> tuple[Vec3, Vec3]:
        """Two-body circular orbit (simple mode, and the real-world start state)."""
        i, raan = self.scenario.inclination_rad, self.raan
        u = self.u0 + self.mean_motion * t
        cu, su = np.cos(u), np.sin(u)
        co, so = np.cos(raan), np.sin(raan)
        ci, si = np.cos(i), np.sin(i)
        r_hat = np.array([co * cu - so * su * ci, so * cu + co * su * ci, su * si])
        t_hat = np.array([-co * su - so * cu * ci, -so * su + co * cu * ci, cu * si])
        return self.radius * r_hat, self.radius * self.mean_motion * t_hat

    def gps(self, t: float) -> tuple[Vec3, Vec3]:
        """Fake GPS fix: true position and velocity plus Gaussian noise."""
        r, v = self.orbit_truth(t)
        s = self.scenario
        return (
            r + self._rng.normal(0.0, s.gps_pos_noise_m, 3),
            v + self._rng.normal(0.0, s.gps_vel_noise_mps, 3),
        )

    # ---- Sun ----

    def sun_eci(self, t: Optional[float] = None) -> Vec3:
        """Unit sun direction, ECI: the real sun at ``t`` in real-world mode, else fixed."""
        if self.real_world and t is not None:
            # Asked several times per tick for the same t; the formula is all trig.
            if self._sun_at[0] != t:
                self._sun_at = (t, sun_direction_eci(self.scenario.epoch_utc + t))
            return self._sun_at[1].copy()
        return self._sun_fixed / np.linalg.norm(self._sun_fixed)

    def in_eclipse(self, t: float, r_eci: Vec3) -> bool:
        """True if the satellite is in Earth's (cylindrical) shadow. Never in simple mode."""
        if not self.real_world:
            return False
        sun = self.sun_eci(t)
        r = np.asarray(r_eci, dtype=np.float64)
        along = dot3(r, sun)
        return along < 0.0 and norm3(r - along * sun) < R_EARTH

    # ---- Ground station ----

    def station_eci(self, t: float) -> tuple[Vec3, Vec3]:
        """Station position [m] and velocity [m/s], ECI (spherical, rotating Earth)."""
        s = self.scenario
        lon = s.station_lon_rad + self.earth_angle(t)
        cl = np.cos(s.station_lat_rad)
        r = R_EARTH * np.array([cl * np.cos(lon), cl * np.sin(lon), np.sin(s.station_lat_rad)])
        v = cross(np.array([0.0, 0.0, OMEGA_EARTH]), r)
        return r, v

    def station_view(self, r_sat_eci: Vec3, v_sat_eci: Vec3, t: float) -> StationView:
        """Line of sight to the station from a satellite state, plus visibility."""
        r_st, v_st = self.station_eci(t)
        los = r_st - np.asarray(r_sat_eci, dtype=np.float64)
        dist = norm3(los)
        direction = los / dist

        # Rate of the unit line of sight: omega = d x d_dot.
        los_dot = v_st - np.asarray(v_sat_eci, dtype=np.float64)
        d_dot = (los_dot - direction * dot3(direction, los_dot)) / dist
        rate = cross(direction, d_dot)

        # sin(elevation) = up . (-direction), up = r_st / |r_st|
        elevation = math.asin(min(1.0, max(-1.0, -dot3(r_st, direction) / norm3(r_st))))
        return StationView(
            direction_eci=direction,
            rate_eci=rate,
            elevation_rad=elevation,
            visible=elevation >= self.scenario.min_elevation_rad,
        )

    # ---- Magnetic field ----

    def mag_field_eci(self, t: float, r_eci: Vec3) -> Vec3:
        """True geomagnetic field [T] at ``r_eci``: tilted dipole fixed to the Earth."""
        angle = self.earth_angle(t)
        c, s = math.cos(angle), math.sin(angle)
        mx, my, mz = (float(m) for m in _MOMENT_ECEF)
        moment = np.array([c * mx - s * my, s * mx + c * my, mz])
        r = np.asarray(r_eci, dtype=np.float64)
        distance = norm3(r)
        r_hat = r / distance
        return DIPOLE_B0 * (R_EARTH / distance) ** 3 * (3.0 * dot3(moment, r_hat) * r_hat - moment)

    def noisy_mag(self, b_true_body: Vec3) -> Vec3:
        """True field in body plus Gaussian white noise [T]."""
        noise = self._rng.normal(0.0, self.scenario.mag_noise_t, 3)
        return np.asarray(b_true_body, dtype=np.float64) + noise

    # ---- Attitude and gyro ----

    def noisy_attitude(self, q_true: Quat) -> Quat:
        """True attitude with a small random body-frame rotation applied."""
        dtheta = self._rng.normal(0.0, self.scenario.attitude_noise_rad, 3)
        dq = unit(np.concatenate(([1.0], 0.5 * dtheta)))
        return unit(multiply(dq, np.asarray(q_true, dtype=np.float64)))

    def noisy_gyro(self, omega_true_body: Vec3) -> Vec3:
        """True body rate plus Gaussian white noise [rad/s]."""
        noise = self._rng.normal(0.0, self.scenario.gyro_noise_radps, 3)
        return np.asarray(omega_true_body, dtype=np.float64) + noise


_J2_FACTOR = 1.5 * J2 * MU_EARTH * R_EARTH**2


def _gravity_j2_floats(x: float, y: float, z: float) -> tuple[float, float, float]:
    r2 = x * x + y * y + z * z
    rn = math.sqrt(r2)
    factor = _J2_FACTOR / rn**5
    z2 = 5.0 * z * z / r2
    k = -MU_EARTH / (r2 * rn)
    return k * x + factor * x * (z2 - 1.0), k * y + factor * y * (z2 - 1.0), k * z + factor * z * (z2 - 3.0)


def _gravity_j2(r: np.ndarray) -> np.ndarray:
    """Gravitational acceleration with J2 [m/s^2]."""
    x, y, z = (float(c) for c in r)
    return np.array(_gravity_j2_floats(x, y, z))


def _rk4_j2(state: np.ndarray, dt: float) -> np.ndarray:
    """One RK4 step of [r, v] under gravity + J2 (plain floats: it runs every tick)."""
    x, y, z, vx, vy, vz = (float(c) for c in state)

    def f(px, py, pz, qx, qy, qz):
        ax, ay, az = _gravity_j2_floats(px, py, pz)
        return qx, qy, qz, ax, ay, az

    h = 0.5 * dt
    k1 = f(x, y, z, vx, vy, vz)
    k2 = f(x + h * k1[0], y + h * k1[1], z + h * k1[2], vx + h * k1[3], vy + h * k1[4], vz + h * k1[5])
    k3 = f(x + h * k2[0], y + h * k2[1], z + h * k2[2], vx + h * k2[3], vy + h * k2[4], vz + h * k2[5])
    k4 = f(x + dt * k3[0], y + dt * k3[1], z + dt * k3[2], vx + dt * k3[3], vy + dt * k3[4], vz + dt * k3[5])
    w = dt / 6.0
    start = (x, y, z, vx, vy, vz)
    return np.array([start[i] + w * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) for i in range(6)])
