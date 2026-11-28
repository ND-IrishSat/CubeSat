import numpy as np
import pytest

from cloversat.control.attitude_pd_law import attitude_pd_torque
from cloversat.geometry.quaternion import from_rotation_matrix

KP = 1.0
KD = 1.0
ZERO = np.zeros(3)
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def _axis_rotation(axis: int, angle: float) -> np.ndarray:
    """Active rotation matrix by ``angle`` about body axis ``axis`` (0=x, 1=y, 2=z)."""
    c, s = np.cos(angle), np.sin(angle)
    # Cyclic pair (x: y,z  y: z,x  z: x,y) so every axis gets a right-handed rotation.
    i, j = (axis + 1) % 3, (axis + 2) % 3
    rot = np.eye(3)
    rot[i, i], rot[i, j], rot[j, i], rot[j, j] = c, -s, s, c
    return rot


def _body_offset_from_identity(axis: int, angle: float) -> np.ndarray:
    """Attitude whose body frame is the identity target rotated +angle about ``axis``.

    Body coords are v_body = R^T v_inertial, so R(body <- inertial) = R_axis^T.
    """
    return from_rotation_matrix(_axis_rotation(axis, angle).T)


def test_zero_error_and_rate_gives_zero_torque() -> None:
    tau = attitude_pd_torque(IDENTITY, IDENTITY, ZERO, ZERO, KP, KD)
    assert np.allclose(tau, 0.0)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_small_offset_gives_restoring_torque(axis: int) -> None:
    # Body rotated +0.1 rad about `axis`: the torque must be negative about that
    # axis (turning it back) and zero about the others.
    q = _body_offset_from_identity(axis, 0.1)

    tau = attitude_pd_torque(q, IDENTITY, ZERO, ZERO, KP, KD)

    assert tau[axis] < 0.0
    assert np.isclose(tau[axis], -KP * np.sin(0.05))
    assert np.allclose(np.delete(tau, axis), 0.0)


def test_rate_term_damps_spin() -> None:
    omega = np.array([0.2, -0.1, 0.05])

    tau = attitude_pd_torque(IDENTITY, IDENTITY, omega, ZERO, KP, KD)

    assert np.allclose(tau, -KD * omega)


def test_q_and_minus_q_give_same_torque() -> None:
    q = _body_offset_from_identity(2, 0.3)

    tau_pos = attitude_pd_torque(q, IDENTITY, ZERO, ZERO, KP, KD)
    tau_neg = attitude_pd_torque(-q, IDENTITY, ZERO, ZERO, KP, KD)

    assert np.allclose(tau_pos, tau_neg)


def test_matching_target_rate_removes_rate_term() -> None:
    omega = np.array([0.0, 0.0, 0.01])

    tau = attitude_pd_torque(IDENTITY, IDENTITY, omega, omega, KP, KD)

    assert np.allclose(tau, 0.0)


def test_rejects_bad_shapes() -> None:
    with pytest.raises(ValueError):
        attitude_pd_torque(np.zeros(3), IDENTITY, ZERO, ZERO, KP, KD)
    with pytest.raises(ValueError):
        attitude_pd_torque(IDENTITY, IDENTITY, np.zeros(4), ZERO, KP, KD)
