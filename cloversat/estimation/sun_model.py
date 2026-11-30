"""Low-precision sun direction.

Purpose:  Predicted sun direction from time (e.g. Astronomical Almanac
          low-precision formula, ~0.01 deg).
Inputs:   UTC time [s since the Unix epoch].
Outputs:  ``s_eci`` unit vector (Earth -> Sun).
Status:   [NEW]
Port from: none

Used by ``sun_target`` when the measured sun vector is invalid, and by
``eclipse_model``.
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.vector_types import Vec3
from cloversat.geometry.frames import utc_to_jd

AU: float = 149597870700.0
"""Astronomical unit [m]."""


def _sun_direction_and_distance(t_utc: float) -> tuple[Vec3, float]:
    """Astronomical Almanac low-precision sun: unit vector and distance [m]."""
    n = utc_to_jd(t_utc) - 2451545.0
    mean_longitude = np.deg2rad((280.460 + 0.9856474 * n) % 360.0)
    mean_anomaly = np.deg2rad((357.528 + 0.9856003 * n) % 360.0)
    ecliptic_longitude = mean_longitude + np.deg2rad(
        1.915 * np.sin(mean_anomaly) + 0.020 * np.sin(2.0 * mean_anomaly)
    )
    obliquity = np.deg2rad(23.439 - 0.0000004 * n)
    distance_au = (
        1.00014 - 0.01671 * np.cos(mean_anomaly) - 0.00014 * np.cos(2.0 * mean_anomaly)
    )
    direction = np.array(
        [
            np.cos(ecliptic_longitude),
            np.cos(obliquity) * np.sin(ecliptic_longitude),
            np.sin(obliquity) * np.sin(ecliptic_longitude),
        ],
        dtype=np.float64,
    )
    return direction, float(distance_au * AU)


def sun_direction_eci(t_utc: float) -> Vec3:
    """Unit vector from Earth to Sun in ECI at ``t_utc``."""
    return _sun_direction_and_distance(t_utc)[0]


def sun_position_eci(t_utc: float) -> Vec3:
    """Earth -> Sun position in ECI [m] (needed for eclipse geometry)."""
    direction, distance = _sun_direction_and_distance(t_utc)
    return direction * distance
