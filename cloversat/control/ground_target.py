"""Ground-station pointing target.

Purpose:  Attitude that points the comm patch at a ground station, with the
          tracking rate needed to follow it during a pass.
Inputs:   Position/velocity ``r_eci``, ``v_eci`` [m, m/s], station direction
          and visibility (estimation/station_model), comm patch normal
          (``SpacecraftParams``), secondary pair to fix roll.
Outputs:  ``AttitudeTarget`` including ``omega_target_body``.
Status:   [NEW] [BLOCKED: HW]
Port from: none

Related open questions: OQ-6, OQ-8 (comms), HW (comm patch placement).
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.state_types import AttitudeTarget
from cloversat.datatypes.vector_types import Vec3
from cloversat.geometry.pointing import align
from cloversat.geometry.quaternion import rotate_vector


def ground_target(
    station_dir_eci: Vec3,
    station_rate_eci: Vec3,
    comm_patch_normal_body: Vec3,
    secondary_body: Vec3,
    secondary_eci: Vec3,
) -> AttitudeTarget:
    """Target attitude: comm patch -> station, plus tracking rate.

    Args:
        station_dir_eci: Unit vector spacecraft -> station, ECI.
        station_rate_eci: Angular rate of that line of sight [rad/s], ECI.
        comm_patch_normal_body: Comm patch boresight (unit), body.
        secondary_body: Secondary body axis to constrain roll.
        secondary_eci: Where that secondary axis should point, ECI.
    """
    station_dir_eci = np.asarray(station_dir_eci, dtype=np.float64)
    station_rate_eci = np.asarray(station_rate_eci, dtype=np.float64)
    secondary_eci = np.asarray(secondary_eci, dtype=np.float64)
    if (
        station_dir_eci.shape != (3,)
        or station_rate_eci.shape != (3,)
        or secondary_eci.shape != (3,)
        or not np.all(np.isfinite(station_dir_eci))
        or not np.all(np.isfinite(station_rate_eci))
        or not np.all(np.isfinite(secondary_eci))
        or np.linalg.norm(station_dir_eci) == 0.0
        or np.linalg.norm(secondary_eci) == 0.0
    ):
        return AttitudeTarget(
            q_target=np.zeros(4, dtype=np.float64),
            omega_target_body=np.zeros(3, dtype=np.float64),
            valid=False,
        )

    station_direction = station_dir_eci / np.linalg.norm(station_dir_eci)
    secondary_direction = secondary_eci / np.linalg.norm(secondary_eci)
    try:
        q_target = align(
            primary_body=comm_patch_normal_body,
            primary_ref=station_direction,
            secondary_body=secondary_body,
            secondary_ref=secondary_direction,
        )
    except ValueError:
        return AttitudeTarget(
            q_target=np.zeros(4, dtype=np.float64),
            omega_target_body=np.zeros(3, dtype=np.float64),
            valid=False,
        )

    return AttitudeTarget(
        q_target=q_target,
        omega_target_body=rotate_vector(q_target, station_rate_eci),
        valid=True,
    )
