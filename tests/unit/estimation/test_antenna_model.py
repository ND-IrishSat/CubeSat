import numpy as np
import pytest

from cloversat.estimation.antenna_model import in_beam, off_boresight_angle
from cloversat.geometry.quaternion import from_rotation_matrix

IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def test_angle_with_identity_attitude():
    assert off_boresight_angle(IDENTITY, [0, 0, 1], [0, 0, 5]) == pytest.approx(0.0)
    assert off_boresight_angle(IDENTITY, [0, 0, 1], [1, 0, 0]) == pytest.approx(np.pi / 2)
    assert off_boresight_angle(IDENTITY, [0, 0, -1], [0, 0, 1]) == pytest.approx(np.pi)


def test_angle_follows_the_attitude():
    # Body turned 90 deg about z: body +x points along inertial +y.
    rz90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    q = from_rotation_matrix(rz90.T)  # inertial -> body
    assert off_boresight_angle(q, [1, 0, 0], [0, 1, 0]) == pytest.approx(0.0, abs=1e-12)
    assert off_boresight_angle(q, [1, 0, 0], [1, 0, 0]) == pytest.approx(np.pi / 2)


def test_in_beam_edges_and_bad_widths():
    tilt = np.radians(9.0)
    direction = [np.sin(tilt), 0.0, np.cos(tilt)]
    assert in_beam(IDENTITY, [0, 0, 1], direction, np.radians(10.0))
    assert not in_beam(IDENTITY, [0, 0, 1], direction, np.radians(8.0))
    for bad in (0.0, -0.1, 4.0, None):
        with pytest.raises(ValueError):
            in_beam(IDENTITY, [0, 0, 1], direction, bad)
