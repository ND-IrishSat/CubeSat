import numpy as np

from cloversat.control.sun_target import sun_target
from cloversat.geometry.quaternion import rotate_vector


def test_sun_target_aligns_panel_with_sun_and_patch_with_nadir() -> None:
    target = sun_target(
        s_eci=np.array([1.0, 0.0, 0.0]),
        r_eci=np.array([0.0, 1.0, 0.0]),
        panel_normal_body=np.array([1.0, 0.0, 0.0]),
        patch_normal_body=np.array([0.0, 0.0, 1.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
    )

    assert target.valid
    assert np.allclose(
        rotate_vector(target.q_target, np.array([1.0, 0.0, 0.0])),
        [1.0, 0.0, 0.0],
    )
    assert np.allclose(
        rotate_vector(target.q_target, np.array([0.0, -1.0, 0.0])),
        [0.0, 0.0, 1.0],
    )
    assert np.allclose(target.omega_target_body, np.zeros(3))


def test_sun_target_uses_measured_body_vector() -> None:
    target = sun_target(
        s_eci=np.array([0.0, 1.0, 0.0]),
        r_eci=np.array([0.0, 0.0, 1.0]),
        panel_normal_body=np.array([1.0, 0.0, 0.0]),
        patch_normal_body=np.array([0.0, 1.0, 0.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        s_body_measured=np.array([1.0, 0.0, 0.0]),
    )

    assert target.valid
    assert np.allclose(
        rotate_vector(target.q_target, np.array([1.0, 0.0, 0.0])),
        [1.0, 0.0, 0.0],
    )
    assert np.allclose(
        rotate_vector(target.q_target, np.array([0.0, 0.0, -1.0])),
        [0.0, 1.0, 0.0],
    )


def test_secondary_pair_can_be_overridden():
    import pytest as _pytest
    from cloversat.geometry.quaternion import rotate_vector as _rot

    sun = np.array([0.0, 1.0, 0.0])
    r = np.array([7e6, 0.0, 0.0])
    q0 = np.array([1.0, 0.0, 0.0, 0.0])
    target = sun_target(sun, r, np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.0]), q0,
                        secondary_body=np.array([1.0, 0.0, 0.0]), secondary_ref_eci=np.array([0.0, 0.0, 1.0]))
    assert target.valid
    np.testing.assert_allclose(_rot(target.q_target, sun), [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(_rot(target.q_target, np.array([0.0, 0.0, 1.0])), [1.0, 0.0, 0.0], atol=1e-12)
    with _pytest.raises(ValueError):
        sun_target(sun, r, np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.0]), q0, secondary_body=np.array([1.0, 0.0, 0.0]))
