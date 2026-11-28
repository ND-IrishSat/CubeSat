import numpy as np

from cloversat.control.ground_target import ground_target
from cloversat.geometry.quaternion import rotate_vector


def test_ground_target_aligns_patch_and_tracks_station() -> None:
    target = ground_target(
        station_dir_eci=np.array([1.0, 0.0, 0.0]),
        station_rate_eci=np.array([0.0, 0.0, 0.1]),
        comm_patch_normal_body=np.array([1.0, 0.0, 0.0]),
        secondary_body=np.array([0.0, 1.0, 0.0]),
        secondary_eci=np.array([0.0, 1.0, 0.0]),
    )

    assert target.valid
    assert np.allclose(
        rotate_vector(target.q_target, np.array([1.0, 0.0, 0.0])),
        [1.0, 0.0, 0.0],
    )
    assert np.allclose(target.omega_target_body, [0.0, 0.0, 0.1])


def test_ground_target_rejects_invalid_station_direction() -> None:
    target = ground_target(
        station_dir_eci=np.zeros(3),
        station_rate_eci=np.zeros(3),
        comm_patch_normal_body=np.array([1.0, 0.0, 0.0]),
        secondary_body=np.array([0.0, 1.0, 0.0]),
        secondary_eci=np.array([0.0, 1.0, 0.0]),
    )

    assert not target.valid
