"""GPS-pointing target.

Purpose:  Attitude that points the GPS patch at zenith for a fix.
Inputs:   Position ``r_eci`` [m], GPS patch normal (``SpacecraftParams``),
          a secondary pair (e.g. panel normal -> sun) to fix the roll.
Outputs:  ``AttitudeTarget``.
Status:   [NEW]
Port from: none

Primary: gps_patch_normal_body -> zenith (r_eci / |r_eci|).

Related open questions: OQ-6, HW (GPS patch placement).
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.state_types import AttitudeTarget
from cloversat.datatypes.vector_types import Vec3
from cloversat.geometry.pointing import align


def gps_target(
    r_eci: Vec3,
    gps_patch_normal_body: Vec3,
    secondary_body: Vec3,
    secondary_eci: Vec3,
) -> AttitudeTarget:
    """Target attitude: GPS patch -> zenith, secondary pair fixes roll.

    Zenith turns at the orbit rate, but this target is an inertial hold
    (``omega_target_body`` zero): it is recomputed every tick, and the lag is
    small against a patch antenna's beamwidth.

    Returns:
        The target, or one with ``valid=False`` if a direction is zero or
        non-finite.
    """
    try:
        q_target = align(gps_patch_normal_body, r_eci, secondary_body, secondary_eci)
    except ValueError:
        return _invalid_target()
    return AttitudeTarget(q_target=q_target, omega_target_body=np.zeros(3), valid=True)


def _invalid_target() -> AttitudeTarget:
    return AttitudeTarget(
        q_target=np.array([1.0, 0.0, 0.0, 0.0]), omega_target_body=np.zeros(3), valid=False
    )
