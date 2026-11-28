import numpy as np

from cloversat.geometry.pointing import align
from cloversat.geometry.quaternion import rotate_vector


def test_align_maps_both_axes() -> None:
    q = align(
        primary_body=np.array([1.0, 0.0, 0.0]),
        primary_ref=np.array([0.0, 1.0, 0.0]),
        secondary_body=np.array([0.0, 0.0, 1.0]),
        secondary_ref=np.array([0.0, 0.0, 1.0]),
    )

    assert np.allclose(rotate_vector(q, np.array([0.0, 1.0, 0.0])), [1.0, 0.0, 0.0])
    assert np.allclose(rotate_vector(q, np.array([0.0, 0.0, 1.0])), [0.0, 0.0, 1.0])
