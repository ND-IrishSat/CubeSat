"""Banquet demo: fake inputs (orbit/GPS, sun, ground station, attitude, gyro).

Purpose:  Generate believable inputs for the banquet demo so the real pointing
          and control code can run without sensors or an estimator.
Inputs:   ``DemoScenario`` settings; true attitude and rate from the demo physics.
Outputs:  Orbit truth, noisy GPS, sun direction, station line of sight and
          visibility, noisy attitude and gyro readings. SI units, ECI frame.
Status:   [NEW] demo-only, not flight code
Port from: none

Deliberately simple stand-ins (not flight models):
    - Circular two-body orbit, no J2. Aimed so the first pass goes straight
      over the station at ``pass_time_s``.
    - Spherical Earth, rotation angle = OMEGA_EARTH * t (ECI and ECEF aligned at t = 0).
    - Fixed sun direction (the real sun barely moves over a few-minute demo), no eclipse.
    - Gaussian noise placeholders, not sensor specs.

Time ``t`` is physical sim time [s] from the start of the run; time warp is
applied by the demo loop, not here.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.geometry.geometry_constants import MU_EARTH, OMEGA_EARTH, R_EARTH
from cloversat.geometry.quaternion import multiply, unit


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
        i = s.inclination_rad
        u_pass = np.arcsin(np.sin(s.station_lat_rad) / np.sin(i))
        station_ra = s.station_lon_rad + OMEGA_EARTH * s.pass_time_s
        self.raan = station_ra - np.arctan2(np.cos(i) * np.sin(u_pass), np.cos(u_pass))
        self.u0 = u_pass - self.mean_motion * s.pass_time_s

    # ---- Orbit ----

    def orbit_truth(self, t: float) -> tuple[Vec3, Vec3]:
        """True position [m] and velocity [m/s], ECI."""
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

    def sun_eci(self) -> Vec3:
        """Fixed unit sun direction, ECI."""
        sun = np.asarray(self.scenario.sun_dir_eci, dtype=np.float64)
        return sun / np.linalg.norm(sun)

    # ---- Ground station ----

    def station_eci(self, t: float) -> tuple[Vec3, Vec3]:
        """Station position [m] and velocity [m/s], ECI (spherical, rotating Earth)."""
        s = self.scenario
        lon = s.station_lon_rad + OMEGA_EARTH * t
        cl = np.cos(s.station_lat_rad)
        r = R_EARTH * np.array([cl * np.cos(lon), cl * np.sin(lon), np.sin(s.station_lat_rad)])
        v = np.cross(np.array([0.0, 0.0, OMEGA_EARTH]), r)
        return r, v

    def station_view(self, r_sat_eci: Vec3, v_sat_eci: Vec3, t: float) -> StationView:
        """Line of sight to the station from a satellite state, plus visibility."""
        r_st, v_st = self.station_eci(t)
        los = r_st - np.asarray(r_sat_eci, dtype=np.float64)
        dist = np.linalg.norm(los)
        direction = los / dist

        # Rate of the unit line of sight: omega = d x d_dot.
        los_dot = v_st - np.asarray(v_sat_eci, dtype=np.float64)
        d_dot = (los_dot - direction * np.dot(direction, los_dot)) / dist
        rate = np.cross(direction, d_dot)

        up = r_st / np.linalg.norm(r_st)
        elevation = float(np.arcsin(np.clip(np.dot(up, -direction), -1.0, 1.0)))
        return StationView(
            direction_eci=direction,
            rate_eci=rate,
            elevation_rad=elevation,
            visible=elevation >= self.scenario.min_elevation_rad,
        )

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
