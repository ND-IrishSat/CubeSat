import numpy as np
import pytest

from cloversat.geometry import frames
from cloversat.geometry.geometry_constants import F_EARTH, R_EARTH


def test_utc_to_jd():
    assert frames.utc_to_jd(0.0) == 2440587.5
    assert frames.utc_to_jd(946728000.0) == 2451545.0  # 2000-01-01T12:00:00Z


def test_gmst_reference_value():
    # Vallado example 3-5: 1992-08-20 12:14 UT1.
    np.testing.assert_allclose(
        np.rad2deg(frames.gmst(2448855.009722)), 152.578787810, atol=1e-4
    )


def test_gmst_advances_one_turn_per_sidereal_day():
    jd = 2460000.25
    sidereal_day = 86164.0905 / 86400.0
    assert 0.0 <= frames.gmst(jd) < 2.0 * np.pi
    np.testing.assert_allclose(frames.gmst(jd + sidereal_day), frames.gmst(jd), atol=1e-6)


def test_eci_ecef_rotation():
    jd = 2460000.25
    matrix = frames.eci_to_ecef_matrix(jd)
    np.testing.assert_allclose(matrix @ matrix.T, np.eye(3), atol=1e-14)
    np.testing.assert_allclose(np.linalg.det(matrix), 1.0)

    r_eci = np.array([4.0e6, -5.0e6, 2.0e6])
    np.testing.assert_allclose(frames.ecef_to_eci(frames.eci_to_ecef(r_eci, jd), jd), r_eci)
    assert frames.eci_to_ecef(r_eci, jd)[2] == r_eci[2]

    # The Greenwich meridian (ECEF +x) sits at right ascension GMST in ECI.
    theta = frames.gmst(jd)
    np.testing.assert_allclose(
        frames.ecef_to_eci(np.array([1.0, 0.0, 0.0]), jd), [np.cos(theta), np.sin(theta), 0.0], atol=1e-14
    )


def test_geodetic_known_points():
    np.testing.assert_allclose(frames.geodetic_to_ecef(0.0, 0.0, 0.0), [R_EARTH, 0.0, 0.0], atol=1e-6)
    polar_radius = R_EARTH * (1.0 - F_EARTH)
    np.testing.assert_allclose(
        frames.geodetic_to_ecef(np.pi / 2.0, 0.0, 100.0), [0.0, 0.0, polar_radius + 100.0], atol=1e-6
    )
    lat, _, alt = frames.ecef_to_geodetic(np.array([0.0, 0.0, -(polar_radius + 250.0)]))
    np.testing.assert_allclose([lat, alt], [-np.pi / 2.0, 250.0], atol=1e-6)


@pytest.mark.parametrize(
    "lat_deg, lon_deg, alt",
    [(41.7, -86.24, 220.0), (-33.9, 151.2, 0.0), (0.0, 180.0, 500e3), (89.9, 10.0, 400e3), (-60.0, -120.0, 20200e3)],
)
def test_geodetic_round_trip(lat_deg, lon_deg, alt):
    lat, lon = np.deg2rad(lat_deg), np.deg2rad(lon_deg)
    lat2, lon2, alt2 = frames.ecef_to_geodetic(frames.geodetic_to_ecef(lat, lon, alt))
    np.testing.assert_allclose(lat2, lat, atol=1e-10)
    np.testing.assert_allclose(np.cos(lon2 - lon), 1.0)
    np.testing.assert_allclose(alt2, alt, atol=1e-3)


def test_body_inertial_are_inverses_and_follow_convention():
    q = np.array([np.cos(0.15), 0.0, 0.0, -np.sin(0.15)])  # body turned +0.3 rad about z
    v = np.array([1.0, 0.0, 0.0])
    np.testing.assert_allclose(frames.inertial_to_body(q, v), [np.cos(0.3), -np.sin(0.3), 0.0], atol=1e-12)
    np.testing.assert_allclose(frames.body_to_inertial(q, frames.inertial_to_body(q, v)), v, atol=1e-12)
