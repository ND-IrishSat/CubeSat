import numpy as np

from cloversat.geometry.quaternion import from_rotation_matrix, to_rotation_matrix


def test_rotation_matrix_round_trip() -> None:
    q = np.array([np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)])

    recovered = from_rotation_matrix(to_rotation_matrix(q))

    assert np.allclose(abs(np.dot(q, recovered)), 1.0)
