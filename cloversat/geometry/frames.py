"""Reference frame transformations.

Purpose:  ECI <-> ECEF (via GMST), ECEF <-> geodetic (WGS-84), body <-> inertial.
Inputs:   Vectors in SI with frame suffixes, UTC time as Julian date.
Outputs:  Vectors in the requested frame; geodetic (lat, lon [rad], alt [m]).
Status:   [NEW]
Port from: none. Replaces ``pyproj`` (used in
           legacy/HardwareInterface/gps_interface.py via the deprecated
           ``pyproj.transform``) so flight code has no pyproj dependency.

ECI here means the frame the orbit propagator outputs (TEME from SGP4 is
treated as ECI for this stage; note any difference where it matters).

Time: ``t_utc`` everywhere in flight code is UTC seconds since the Unix epoch
(1970-01-01T00:00:00Z); ``utc_to_jd`` converts it to a Julian date. UT1 is
approximated by UTC (error < 0.9 s, i.e. < 0.004 deg of Earth rotation).

Related open questions: OQ-10 (flight language may change implementation).
"""
from __future__ import annotations

import numpy as np
import numpy.typing as npt

from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.geometry.geometry_constants import F_EARTH, R_EARTH
from cloversat.geometry.quaternion import conjugate, rotate_vector

JD_UNIX_EPOCH: float = 2440587.5
"""Julian date of 1970-01-01T00:00:00Z."""

_E2: float = F_EARTH * (2.0 - F_EARTH)
"""WGS-84 first eccentricity squared [-]."""


def utc_to_jd(t_utc: float) -> float:
    """Julian date from UTC seconds since the Unix epoch."""
    return JD_UNIX_EPOCH + t_utc / 86400.0


def gmst(jd_ut1: float) -> float:
    """Greenwich mean sidereal time [rad] at Julian date ``jd_ut1``.

    IAU 1982 model (Vallado, "Fundamentals of Astrodynamics", eq. 3-47),
    wrapped to [0, 2*pi).
    """
    t = (jd_ut1 - 2451545.0) / 36525.0
    seconds = (
        67310.54841
        + (876600.0 * 3600.0 + 8640184.812866) * t
        + 0.093104 * t * t
        - 6.2e-6 * t * t * t
    )
    return float(np.deg2rad((seconds % 86400.0) / 240.0))


def eci_to_ecef_matrix(jd_ut1: float) -> npt.NDArray[np.float64]:
    """3x3 rotation taking ECI vectors to ECEF (Earth rotation by GMST)."""
    theta = gmst(jd_ut1)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def eci_to_ecef(r_eci: Vec3, jd_ut1: float) -> Vec3:
    """Rotate a position/direction from ECI to ECEF."""
    return eci_to_ecef_matrix(jd_ut1) @ np.asarray(r_eci, dtype=np.float64)


def ecef_to_eci(r_ecef: Vec3, jd_ut1: float) -> Vec3:
    """Rotate a position/direction from ECEF to ECI."""
    return eci_to_ecef_matrix(jd_ut1).T @ np.asarray(r_ecef, dtype=np.float64)


def ecef_to_geodetic(r_ecef: Vec3) -> tuple[float, float, float]:
    """WGS-84 geodetic ``(lat [rad], lon [rad], alt [m])`` from ECEF position."""
    x, y, z = np.asarray(r_ecef, dtype=np.float64)
    lon = float(np.arctan2(y, x))
    p = float(np.hypot(x, y))

    if p < 1e-6:
        # On the polar axis: latitude is +/-90 deg and longitude is arbitrary.
        polar_radius = R_EARTH * (1.0 - F_EARTH)
        return float(np.copysign(np.pi / 2.0, z)), lon, float(abs(z) - polar_radius)

    lat = float(np.arctan2(z, p * (1.0 - _E2)))
    alt = 0.0
    for _ in range(10):
        n = R_EARTH / np.sqrt(1.0 - _E2 * np.sin(lat) ** 2)
        alt = p / np.cos(lat) - n
        lat = float(np.arctan2(z, p * (1.0 - _E2 * n / (n + alt))))
    return lat, lon, float(alt)


def geodetic_to_ecef(lat: float, lon: float, alt: float) -> Vec3:
    """ECEF position [m] from WGS-84 geodetic ``lat, lon [rad], alt [m]``."""
    n = R_EARTH / np.sqrt(1.0 - _E2 * np.sin(lat) ** 2)
    return np.array(
        [
            (n + alt) * np.cos(lat) * np.cos(lon),
            (n + alt) * np.cos(lat) * np.sin(lon),
            (n * (1.0 - _E2) + alt) * np.sin(lat),
        ],
        dtype=np.float64,
    )


def inertial_to_body(q: Quat, v_inertial: Vec3) -> Vec3:
    """Express an inertial vector in body frame using ``q`` (body <- inertial)."""
    return rotate_vector(q, v_inertial)


def body_to_inertial(q: Quat, v_body: Vec3) -> Vec3:
    """Express a body vector in the inertial frame using ``q`` (body <- inertial)."""
    return rotate_vector(conjugate(q), v_body)
