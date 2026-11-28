"""Two-vector alignment.

Purpose:  Build the attitude that aligns a primary body axis with a primary
          reference direction, and gets a secondary body axis as close as
          possible to a secondary reference direction.
Inputs:   Unit-ish vectors: two in body frame, two in inertial frame.
Outputs:  ``Quat`` (body <- inertial).
Status:   [NEW]
Port from: none. See legacy/Utils/transformations.py ``vector_to_quaternion``
           for the old single-vector version (copied into
           ``geometry/quaternion.py``'s legacy block).

Used by every pointing target in ``control/*_target.py`` (e.g. panel normal ->
sun with a patch aimed at Earth in free roll).

Degenerate case: if the primary and secondary references (or body vectors)
are parallel, the secondary constraint is undefined. Fall back to any
perpendicular secondary and report it via the ``degenerate`` flag.

Related open questions: none.
"""
from __future__ import annotations

import numpy as np

from cloversat.datatypes.vector_types import Quat, Vec3


def align(
    primary_body: Vec3,
    primary_ref: Vec3,
    secondary_body: Vec3,
    secondary_ref: Vec3,
) -> Quat:
    """Attitude that puts ``primary_body`` on ``primary_ref`` exactly and
    ``secondary_body`` as close as possible to ``secondary_ref``.

    Refs are in the inertial frame. Uses the degenerate fallback when the
    secondary pair is parallel to the primary pair.
    """
    primary_body = _unit_vector(primary_body, "primary_body")
    secondary_body = _unit_vector(secondary_body, "secondary_body")
    primary_ref = _unit_vector(primary_ref, "primary_ref")
    secondary_ref = _unit_vector(secondary_ref, "secondary_ref")

    body_y = np.cross(primary_body, secondary_body)
    if np.linalg.norm(body_y) == 0.0:
        secondary_body = fallback_secondary(primary_body)
        body_y = np.cross(primary_body, secondary_body)
    body_y = _unit_vector(body_y, "body basis")
    body_x = np.cross(body_y, primary_body)

    ref_y = np.cross(primary_ref, secondary_ref)
    if np.linalg.norm(ref_y) == 0.0:
        secondary_ref = fallback_secondary(primary_ref)
        ref_y = np.cross(primary_ref, secondary_ref)
    ref_y = _unit_vector(ref_y, "reference basis")
    ref_x = np.cross(ref_y, primary_ref)

    body_basis = np.column_stack((primary_body, body_x, body_y))
    ref_basis = np.column_stack((primary_ref, ref_x, ref_y))
    from .quaternion import from_rotation_matrix

    return from_rotation_matrix(body_basis @ ref_basis.T)


def is_degenerate(primary: Vec3, secondary: Vec3, tol_rad: float = 1e-3) -> bool:
    """True if ``primary`` and ``secondary`` are within ``tol_rad`` of parallel."""
    primary = _unit_vector(primary, "primary")
    secondary = _unit_vector(secondary, "secondary")
    return np.linalg.norm(np.cross(primary, secondary)) <= np.sin(tol_rad)


def fallback_secondary(primary: Vec3) -> Vec3:
    """Any unit vector perpendicular to ``primary`` (deterministic choice)."""
    primary = _unit_vector(primary, "primary")
    reference = np.array([1.0, 0.0, 0.0])
    if abs(np.dot(primary, reference)) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])
    return _unit_vector(np.cross(primary, reference), "fallback")


def _unit_vector(vector: Vec3, name: str) -> Vec3:
    vector = np.asarray(vector, dtype=np.float64)
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must be a finite 3-vector")
    norm = np.linalg.norm(vector)
    if norm == 0.0:
        raise ValueError(f"{name} must be non-zero")
    return vector / norm
