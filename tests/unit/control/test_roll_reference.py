import numpy as np
import pytest

from cloversat.control.roll_reference import orbit_normal, pick_roll_reference, separation_from_axis


def test_separation_ignores_the_sense_of_the_axis():
    assert separation_from_axis([0, 0, 1], [0, 0, -5]) == pytest.approx(0.0)
    assert separation_from_axis([0, 0, 1], [1, 0, 0]) == pytest.approx(np.pi / 2)


def test_uses_the_preferred_reference_unless_it_is_too_close_to_the_primary():
    primary = [0.0, 0.0, 1.0]
    far = [1.0, 0.0, 0.2]
    near = [np.sin(np.radians(10)), 0.0, -np.cos(np.radians(10))]  # 10 deg from the -Z end
    fallback = [0.0, 2.0, 0.0]
    np.testing.assert_allclose(pick_roll_reference(primary, far, fallback), np.array(far) / np.linalg.norm(far))
    np.testing.assert_allclose(pick_roll_reference(primary, near, fallback), [0.0, 1.0, 0.0])
    np.testing.assert_allclose(pick_roll_reference(primary, near, fallback, min_separation=np.radians(5)), near)


def test_orbit_normal_and_bad_input():
    np.testing.assert_allclose(orbit_normal([7e6, 0, 0], [0, 7500.0, 0]), [0, 0, 1])
    with pytest.raises(ValueError):
        pick_roll_reference([0, 0, 0], [1, 0, 0], [0, 1, 0])
