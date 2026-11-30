import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.config.demo_profile import build_demo_config  # noqa: E402
from cloversat.geometry.frames import gmst, utc_to_jd  # noqa: E402
from cloversat.geometry.geometry_constants import OMEGA_EARTH, R_EARTH  # noqa: E402
from cloversat.geometry.quaternion import from_rotation_matrix  # noqa: E402
from tools.demo.inputs import DemoInputs, DemoScenario  # noqa: E402
from tools.demo.physics import DemoPhysics  # noqa: E402
from tools.demo.run_demo import DEMO_EPOCH_UTC, DemoLoop  # noqa: E402
from tools.demo.sensors import DemoGps, DemoSunSensor  # noqa: E402


@pytest.fixture(scope="module")
def real():
    return DemoInputs(DemoScenario(epoch_utc=DEMO_EPOCH_UTC, pass_time_s=3000.0))


def test_earth_turns_from_the_real_orientation(real):
    theta0 = gmst(utc_to_jd(DEMO_EPOCH_UTC))
    assert real.earth_angle(0.0) == pytest.approx(theta0)
    assert real.earth_angle(1000.0) - theta0 == pytest.approx(OMEGA_EARTH * 1000.0)
    assert real.utc(10.0) == DEMO_EPOCH_UTC + 10.0


def test_first_pass_is_still_aimed_over_notre_dame(real):
    r, v = real.orbit_truth(3000.0)
    assert np.degrees(real.station_view(r, v, 3000.0).elevation_rad) > 85.0


def test_j2_orbit_keeps_going_for_a_day_with_eclipses(real):
    altitudes, shadow = [], []
    for t in np.arange(0.0, 86400.0, 300.0):
        r, v = real.orbit_truth(t)
        altitudes.append((np.linalg.norm(r) - R_EARTH) / 1000.0)
        shadow.append(real.in_eclipse(t, r))
    assert 480.0 < min(altitudes) and max(altitudes) < 520.0
    # This date's orbit is nearly edge-on to the sun, so eclipses are short, but they happen.
    assert 0.0 < np.mean(shadow) < 0.5
    r_a, v_a = real.orbit_truth(12345.6)
    r_b, v_b = real.orbit_truth(12345.6)
    np.testing.assert_array_equal(r_a, r_b)
    with pytest.raises(ValueError):
        real.orbit_truth(-1.0)


def test_sun_moves_with_the_date_and_simple_mode_is_unchanged(real):
    a, b = real.sun_eci(0.0), real.sun_eci(86400.0)
    assert np.isclose(np.linalg.norm(a), 1.0) and 0.8 < np.degrees(np.arccos(a @ b)) < 1.2  # about 1 deg a day
    simple = DemoInputs()
    assert simple.earth_angle(100.0) == pytest.approx(OMEGA_EARTH * 100.0)
    assert not simple.in_eclipse(0.0, -simple.sun_eci() * (R_EARTH + 500e3))


def _physics(q0):
    sc = build_demo_config().spacecraft
    return sc, DemoPhysics(
        inertia_body=sc.inertia_body, wheel_inertia=sc.wheels[0].spin_axis_inertia,
        wheel_matrix=sc.wheel_matrix, wheel_max_speed=sc.wheels[0].max_speed, q0=q0,
    )


def test_gps_locks_only_with_sky_in_its_cone_after_the_first_fix_time(real):
    r, _ = real.orbit_truth(0.0)
    zenith = r / np.linalg.norm(r)
    # Attitude that puts body +Z (the GPS patch) on zenith, and one that points it at the ground.
    x = np.cross(zenith, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    up = from_rotation_matrix(np.column_stack((x, np.cross(zenith, x), zenith)).T)
    down = from_rotation_matrix(np.column_stack((x, -np.cross(zenith, x), -zenith)).T)
    for q0, should_lock in ((up, True), (down, False)):
        sc, physics = _physics(q0)
        gps = DemoGps(physics, real, sc.gps_patch_normal_body, sc.gps_half_fov, ttff_s=30.0)
        assert not gps.read_gps().valid
        for _ in range(301):
            physics.t += 0.1
            sample = gps.read_gps()
        assert sample.valid is should_lock and gps.locked is should_lock


def test_sun_sensor_is_dark_in_eclipse(real):
    sc, physics = _physics(np.array([1.0, 0.0, 0.0, 0.0]))
    sensor = DemoSunSensor(physics, real)
    for t in np.arange(0.0, 6000.0, 60.0):
        physics.t = t
        r, _ = real.orbit_truth(t)
        dark = real.in_eclipse(t, r)
        assert sensor.read_sun().valid is (not dark)
        assert sensor.read_sun_channels().value[0] == (0.0 if dark else 1.0)


def test_downlink_needs_the_station_in_the_comm_beam():
    loop = DemoLoop(preset="operational")
    frames = []
    while loop.physics.t < 700.0:
        frames.append(loop.tick())
    visible = [f for f in frames if f.station_visible]
    assert visible
    for f in visible:
        assert f.downlink is (np.degrees(f.patch_station_angle_rad) <= 10.0)
    assert not any(f.downlink for f in frames if not f.station_visible)
