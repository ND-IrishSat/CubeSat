import numpy as np

from cloversat.control.gps_target import gps_target
from cloversat.geometry.quaternion import rotate_vector

PATCH = np.array([0.0, 0.0, -1.0])
PANEL = np.array([1.0, 0.0, 0.0])


def test_patch_points_at_zenith():
    r_eci = np.array([4.0e6, -5.0e6, 2.0e6])
    sun = np.array([0.9, 0.2, 0.1])

    target = gps_target(r_eci, PATCH, PANEL, sun)

    assert target.valid
    zenith = r_eci / np.linalg.norm(r_eci)
    np.testing.assert_allclose(rotate_vector(target.q_target, zenith), PATCH, atol=1e-12)
    np.testing.assert_array_equal(target.omega_target_body, np.zeros(3))
    assert np.dot(rotate_vector(target.q_target, sun), PANEL) > 0.0


def test_zero_position_gives_invalid_target():
    assert not gps_target(np.zeros(3), PATCH, PANEL, np.array([1.0, 0.0, 0.0])).valid
