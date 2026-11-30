"""Choose the secondary (roll) reference for a pointing target.

Purpose:  Every target fixes one body axis exactly; the secondary pair decides
          the roll about it. This picks the inertial direction the secondary
          body axis should aim at: a preferred one, or a fallback when the
          preferred direction is too close to the primary (then it could not
          set the roll and the roll would swing).
Inputs:   Primary reference, preferred and fallback references (ECI, any
          length), minimum separation [rad].
Outputs:  The reference to use (unit vector, ECI).
Status:   [NEW] the choices of reference per mode are placeholders until
          the team settles sensor and panel placement (HW).
Port from: none

Current use (``tools/demo/run_demo.py``), with sun sensors on +-Z and two side
faces:
    Sun point     +Z (panels) -> sun; side sensor face -> orbit normal,
                  else keep the current roll.
    Ground point  -Z (comm) -> station; side sensor face -> sun, else orbit normal.
    GPS point     +Z (GPS) -> zenith; side sensor face -> sun, else orbit normal.
Aiming a side sensor at the sun keeps a sun measurement while the Z axis is
busy; orbit normal keeps the roll nearly constant over an orbit (least wheel
work).
"""
from __future__ import annotations

import math

import numpy as np

from cloversat.datatypes.vector_types import Vec3
from cloversat.geometry.vector_math import cross, dot3, norm3

DEFAULT_MIN_SEPARATION = np.radians(15.0)


def _unit(v: Vec3) -> np.ndarray:
    v = np.asarray(v, dtype=np.float64)
    if v.shape != (3,):
        raise ValueError("expected a finite, non-zero 3-vector")
    norm = norm3(v)
    if not math.isfinite(norm) or norm == 0.0:
        raise ValueError("expected a finite, non-zero 3-vector")
    return v / norm


def separation_from_axis(axis: Vec3, direction: Vec3) -> float:
    """Angle between ``direction`` and the line along ``axis`` (either sense) [rad]."""
    c = abs(dot3(_unit(axis), _unit(direction)))
    return math.acos(min(1.0, c))


def pick_roll_reference(
    primary_ref: Vec3,
    preferred_ref: Vec3,
    fallback_ref: Vec3,
    min_separation: float = DEFAULT_MIN_SEPARATION,
) -> Vec3:
    """``preferred_ref`` unless it is within ``min_separation`` of the primary line, else ``fallback_ref``."""
    if separation_from_axis(primary_ref, preferred_ref) >= min_separation:
        return _unit(preferred_ref)
    return _unit(fallback_ref)


def orbit_normal(r_eci: Vec3, v_eci: Vec3) -> Vec3:
    """Unit orbit normal ``r x v`` (ECI)."""
    return _unit(cross(_unit(r_eci), np.asarray(v_eci, dtype=np.float64)))
