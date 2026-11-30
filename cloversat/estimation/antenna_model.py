"""Antenna pointing geometry.

Purpose:  Decide whether a direction falls inside an antenna's beam, given the
          attitude: the comm patch must be pointed at the ground station to be
          heard, and the GPS patch must see the sky to track.
Inputs:   Attitude ``q`` ([w, x, y, z], inertial -> body), the antenna's
          boresight in body, a direction in ECI, the beam half-angle [rad].
Outputs:  Off-boresight angle [rad]; in-beam flag.
Status:   [NEW] beam widths are placeholders in ``SpacecraftParams`` until the
          comms team supplies the patch patterns (HW).
Port from: none

This is geometry only. There is no uplink, so "in beam" means the station can
receive what we transmit (downlink coverage), not that a link is established.
A hard cut at the half-power angle; a gain pattern can replace it later.

Related open questions: OQ-8 (comms), HW (antenna patterns and placement).
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.geometry.quaternion import conjugate, rotate_vector


def off_boresight_angle(q: Quat, boresight_body: Vec3, direction_eci: Vec3) -> float:
    """Angle between an antenna's boresight and a direction [rad].

    Args:
        q: Attitude, inertial -> body.
        boresight_body: Antenna boresight, body frame (any length).
        direction_eci: Direction to the other end (station, zenith), ECI (any length).
    """
    boresight_eci = rotate_vector(conjugate(np.asarray(q, dtype=np.float64)), np.asarray(boresight_body, dtype=np.float64))
    a = boresight_eci / np.linalg.norm(boresight_eci)
    b = np.asarray(direction_eci, dtype=np.float64)
    b = b / np.linalg.norm(b)
    return float(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))


def in_beam(q: Quat, boresight_body: Vec3, direction_eci: Vec3, half_angle: float) -> bool:
    """True if ``direction_eci`` is within ``half_angle`` [rad] of the boresight."""
    if half_angle is None or not 0.0 < half_angle <= np.pi:
        raise ValueError("half_angle must be in (0, pi] radians")
    return off_boresight_angle(q, boresight_body, direction_eci) <= half_angle
