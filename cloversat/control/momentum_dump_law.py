"""Momentum dump control law.

Purpose:  Unload stored wheel momentum with the magnetorquers.
Inputs:   Field ``B_body`` [T], wheel momentum ``h_wheels_body`` [N*m*s],
          gain k [1/s], start/stop thresholds [N*m*s].
Outputs:  Dipole ``m_body`` [A*m^2]; wheel torque on the body [N*m]; whether to
          be dumping.
Status:   [NEW]
Port from: none

Physics: wheels only trade momentum with the body, so removing it needs an
external torque, ``tau = m x B`` from the torquers. The wheels slow only if they
are commanded to take that torque up.

    Dipole:        m = k (h x B) / |B|^2
    Torque:        tau = m x B = -k h_perp      (h_perp: part of h normal to B)
    Wheels:        tau_wheel = -(m x B)         torque on the body from wheels
    Result:        dh/dt = -tau_wheel = -k h_perp, body torque cancels to zero

The order of the cross product matters: ``B x h`` pumps momentum *into* the
wheels.

Using the two functions:
    Holding attitude  wheel torque = ``attitude_pd_torque`` + ``dump_wheel_torque``
    No attitude hold  wheel torque = ``dump_wheel_torque`` alone. Needs no
                      attitude or rate, only B and wheel speeds. Model errors
                      slowly build body rate; re-point afterward.

``dump_wheel_torque`` must be given the dipole the coils are producing *right
now*: after allocation limits, and zero whenever the scheduler has them off.
Otherwise the wheels push on the body with nothing to balance them.

Only ``h_perp`` can be removed at any instant. The rest waits until the field
direction changes along the orbit, so a dump may take a large part of an orbit.
Allocation must limit a dipole by scaling all axes together; clipping axes
separately turns the torque and can add momentum.

``DumpState`` is the start/stop hysteresis, drawn in ``docs/state_flow.md``. The
OPERATIONAL mode handler holds the state and decides when to preempt (OQ-6).

Related open questions: OQ-4 (gain, momentum limits), OQ-6 (when dump preempts).

Later:
    - Dump toward a bias momentum so wheels stay away from zero speed.
"""
from __future__ import annotations

from enum import Enum

import numpy as np

from cloversat.datatypes.vector_types import Vec3


class DumpState(Enum):
    """Whether a momentum dump is wanted."""

    IDLE = "idle"
    DUMPING = "dumping"


DUMP_STATE_TRANSITIONS: dict[DumpState, frozenset[DumpState]] = {
    DumpState.IDLE: frozenset({DumpState.DUMPING}),
    DumpState.DUMPING: frozenset({DumpState.IDLE}),
}


def _vector(name: str, value: Vec3) -> np.ndarray:
    v = np.asarray(value, dtype=np.float64)
    if v.shape != (3,) or not np.all(np.isfinite(v)):
        raise ValueError(f"{name} must be 3 finite values")
    return v


def momentum_dump_dipole(B_body: Vec3, h_wheels_body: Vec3, gain: float) -> Vec3:
    """Dump dipole ``m = k (h x B) / |B|^2`` [A*m^2]; zero if |B| == 0.

    Args:
        B_body: Magnetic field, body frame [T].
        h_wheels_body: Total wheel angular momentum, body frame [N*m*s].
        gain: k [1/s]; momentum normal to B decays at about this rate.

    Returns:
        Requested dipole [A*m^2], before torquer limits.
    """
    B = _vector("B_body", B_body)
    h = _vector("h_wheels_body", h_wheels_body)
    if not np.isfinite(gain) or gain < 0:
        raise ValueError("gain must be finite and nonnegative")
    B_squared = float(np.dot(B, B))
    if B_squared == 0.0:
        return np.zeros(3, dtype=np.float64)
    return gain * np.cross(h, B) / B_squared


def dump_wheel_torque(m_applied_body: Vec3, B_body: Vec3) -> Vec3:
    """Torque the wheels must put on the body to cancel the torquers [N*m].

    ``-(m x B)``, so the wheels absorb the external torque and shed momentum.

    Args:
        m_applied_body: Dipole the coils are producing now [A*m^2]; zero when
            they are off.
        B_body: Magnetic field, body frame [T].
    """
    return -np.cross(_vector("m_applied_body", m_applied_body), _vector("B_body", B_body))


def next_dump_state(state: DumpState, h_wheels_body: Vec3, h_start: float, h_stop: float) -> DumpState:
    """Hysteresis on |h|: start above ``h_start``, stop below ``h_stop`` [N*m*s].

    Between the two the state holds, so momentum hovering near one threshold
    can't toggle the sub-mode.
    """
    if not (np.isfinite(h_start) and np.isfinite(h_stop) and 0 <= h_stop < h_start):
        raise ValueError("need finite thresholds with 0 <= h_stop < h_start")
    size = float(np.linalg.norm(_vector("h_wheels_body", h_wheels_body)))
    if state is DumpState.IDLE and size > h_start:
        return DumpState.DUMPING
    if state is DumpState.DUMPING and size < h_stop:
        return DumpState.IDLE
    return state


def dump_active(h_wheels_body: Vec3, was_active: bool, h_start: float, h_stop: float) -> bool:
    """Boolean form of ``next_dump_state``: True while a dump is wanted.

    Kept for ``control.controller.Controller``, which holds a plain flag.
    """
    state = DumpState.DUMPING if was_active else DumpState.IDLE
    return next_dump_state(state, h_wheels_body, h_start, h_stop) is DumpState.DUMPING
