import numpy as np
import pytest

from cloversat.control.wheel_allocation import allocate_wheel_torque, allocation_matrix

LIMIT = 0.45e-3  # [N*m], demo wheel limit

# Legacy NASA 4-wheel pyramid (legacy/params.py TRANSFORMATION): three axis
# wheels plus one skewed wheel along (1, 1, 1)/sqrt(3).
_A = 1.0 / np.sqrt(3.0)
PYRAMID = np.array(
    [
        [1.0, 0.0, 0.0, _A],
        [0.0, 1.0, 0.0, _A],
        [0.0, 0.0, 1.0, _A],
    ]
)


def test_orthogonal_wheels_pass_torque_through() -> None:
    tau = np.array([1e-4, -2e-4, 3e-4])

    assert np.allclose(allocate_wheel_torque(tau, np.eye(3), LIMIT), tau)


def test_under_limit_is_not_scaled() -> None:
    tau = np.array([LIMIT, -LIMIT, 0.5 * LIMIT])

    assert np.allclose(allocate_wheel_torque(tau, np.eye(3), LIMIT), tau)


def test_saturation_scales_uniformly_and_keeps_direction() -> None:
    tau = np.array([0.9e-3, 0.3e-3, 0.0])

    out = allocate_wheel_torque(tau, np.eye(3), LIMIT)

    assert np.allclose(out, [0.45e-3, 0.15e-3, 0.0])
    assert np.isclose(np.max(np.abs(out)), LIMIT)
    assert np.allclose(np.cross(out, tau), 0.0)


def test_pyramid_reproduces_requested_torque() -> None:
    tau = np.array([1e-4, -5e-5, 2e-4])

    tau_wheels = allocate_wheel_torque(tau, PYRAMID, LIMIT)

    assert tau_wheels.shape == (4,)
    assert np.allclose(PYRAMID @ tau_wheels, tau)


def test_allocation_matrix_shape() -> None:
    assert allocation_matrix(np.eye(3)).shape == (3, 3)
    assert allocation_matrix(PYRAMID).shape == (4, 3)


@pytest.mark.parametrize(
    "wheel_matrix",
    [np.eye(4), np.ones((3, 2)), np.ones(3), np.full((3, 3), np.nan)],
)
def test_rejects_bad_wheel_matrix(wheel_matrix: np.ndarray) -> None:
    with pytest.raises(ValueError):
        allocation_matrix(wheel_matrix)


@pytest.mark.parametrize("limit", [0.0, -1.0, np.nan])
def test_rejects_bad_limit(limit: float) -> None:
    with pytest.raises(ValueError):
        allocate_wheel_torque(np.zeros(3), np.eye(3), limit)


def test_rejects_bad_torque() -> None:
    with pytest.raises(ValueError):
        allocate_wheel_torque(np.zeros(4), np.eye(3), LIMIT)
