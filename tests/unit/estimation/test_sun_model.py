from datetime import datetime, timezone

import numpy as np

from cloversat.estimation.sun_model import AU, sun_direction_eci, sun_position_eci


def utc(*args):
    return datetime(*args, tzinfo=timezone.utc).timestamp()


def test_direction_is_unit():
    np.testing.assert_allclose(np.linalg.norm(sun_direction_eci(utc(2026, 11, 27))), 1.0)


def test_march_equinox_points_along_x():
    # 2026 March equinox: 20 March, 14:46 UTC.
    s = sun_direction_eci(utc(2026, 3, 20, 14, 46))
    np.testing.assert_allclose(s, [1.0, 0.0, 0.0], atol=5e-4)


def test_solstice_declinations():
    june = sun_direction_eci(utc(2026, 6, 21, 8, 25))
    december = sun_direction_eci(utc(2026, 12, 21, 20, 50))
    np.testing.assert_allclose(np.rad2deg(np.arcsin(june[2])), 23.44, atol=0.02)
    np.testing.assert_allclose(np.rad2deg(np.arcsin(december[2])), -23.44, atol=0.02)
    np.testing.assert_allclose(june[:2], [0.0, np.cos(np.deg2rad(23.44))], atol=2e-3)


def test_distance_is_about_one_au_and_closest_in_january():
    january = np.linalg.norm(sun_position_eci(utc(2026, 1, 4)))
    july = np.linalg.norm(sun_position_eci(utc(2026, 7, 5)))
    np.testing.assert_allclose(january / AU, 0.9833, atol=1e-3)
    np.testing.assert_allclose(july / AU, 1.0167, atol=1e-3)
    np.testing.assert_allclose(
        sun_position_eci(utc(2026, 7, 5)) / july, sun_direction_eci(utc(2026, 7, 5))
    )
