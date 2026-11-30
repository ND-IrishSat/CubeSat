import numpy as np

from cloversat.geometry.vector_math import cross


def test_cross_matches_numpy():
    rng = np.random.default_rng(3)
    for _ in range(20):
        a, b = rng.standard_normal(3), rng.standard_normal(3)
        np.testing.assert_allclose(cross(a, b), np.cross(a, b), atol=1e-15)


def test_cross_accepts_lists_and_returns_float_array():
    result = cross([1, 0, 0], [0, 1, 0])
    np.testing.assert_array_equal(result, [0.0, 0.0, 1.0])
    assert result.dtype == np.float64 and result.shape == (3,)
