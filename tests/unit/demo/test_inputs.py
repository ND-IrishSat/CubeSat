import sys
from pathlib import Path

import numpy as np
import pytest

# tools/ is not an installed package; make the repo root importable for this test.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.geometry.geometry_constants import MU_EARTH  # noqa: E402
from cloversat.geometry.quaternion import error_quaternion  # noqa: E402
from tools.demo.inputs import DemoInputs, DemoScenario  # noqa: E402


@pytest.fixture
def inputs() -> DemoInputs:
    return DemoInputs()


def test_orbit_is_circular(inputs: DemoInputs) -> None:
    for t in (0.0, 1234.0, 5000.0):
        r, v = inputs.orbit_truth(t)
        assert np.isclose(np.linalg.norm(r), inputs.radius)
        assert np.isclose(np.linalg.norm(v), np.sqrt(MU_EARTH / inputs.radius))
        assert np.isclose(np.dot(r, v), 0.0, atol=1e-3 * np.linalg.norm(r))


def test_velocity_matches_position_derivative(inputs: DemoInputs) -> None:
    dt = 0.01
    _, v = inputs.orbit_truth(100.0)
    r_minus, _ = inputs.orbit_truth(100.0 - dt)
    r_plus, _ = inputs.orbit_truth(100.0 + dt)
    # Central difference; absolute tolerance because one component is near zero.
    assert np.allclose((r_plus - r_minus) / (2 * dt), v, atol=1e-3)


def test_satellite_passes_overhead_at_pass_time(inputs: DemoInputs) -> None:
    t = inputs.scenario.pass_time_s
    r, v = inputs.orbit_truth(t)

    view = inputs.station_view(r, v, t)

    assert view.visible
    assert np.isclose(view.elevation_rad, np.pi / 2, atol=np.radians(0.1))


def test_station_not_visible_half_an_orbit_later(inputs: DemoInputs) -> None:
    t = inputs.scenario.pass_time_s + 0.5 * inputs.period_s
    r, v = inputs.orbit_truth(t)

    assert not inputs.station_view(r, v, t).visible


def test_station_rate_matches_direction_change(inputs: DemoInputs) -> None:
    t = inputs.scenario.pass_time_s - 60.0
    dt = 0.01
    r0, v0 = inputs.orbit_truth(t)
    r1, v1 = inputs.orbit_truth(t + dt)
    view0 = inputs.station_view(r0, v0, t)
    view1 = inputs.station_view(r1, v1, t + dt)

    d_dot_numeric = (view1.direction_eci - view0.direction_eci) / dt
    d_dot_from_rate = np.cross(view0.rate_eci, view0.direction_eci)

    assert np.allclose(d_dot_from_rate, d_dot_numeric, rtol=1e-3, atol=1e-8)


def test_sun_is_unit(inputs: DemoInputs) -> None:
    assert np.isclose(np.linalg.norm(inputs.sun_eci()), 1.0)


def test_gps_noise_size() -> None:
    inputs = DemoInputs(DemoScenario(seed=1))
    errors = np.array([inputs.gps(0.0)[0] - inputs.orbit_truth(0.0)[0] for _ in range(2000)])

    assert np.isclose(errors.std(), inputs.scenario.gps_pos_noise_m, rtol=0.1)


def test_same_seed_repeats() -> None:
    a = DemoInputs(DemoScenario(seed=7)).gps(10.0)[0]
    b = DemoInputs(DemoScenario(seed=7)).gps(10.0)[0]
    assert np.allclose(a, b)


def test_noisy_attitude_is_unit_and_close(inputs: DemoInputs) -> None:
    q_true = np.array([1.0, 0.0, 0.0, 0.0])

    for _ in range(200):
        q = inputs.noisy_attitude(q_true)
        angle = 2.0 * np.arccos(np.clip(error_quaternion(q_true, q)[0], -1.0, 1.0))
        assert np.isclose(np.linalg.norm(q), 1.0)
        assert angle < 6.0 * inputs.scenario.attitude_noise_rad


def test_noisy_gyro_is_close(inputs: DemoInputs) -> None:
    omega = np.array([0.01, -0.02, 0.005])

    reading = inputs.noisy_gyro(omega)

    assert np.allclose(reading, omega, atol=6.0 * inputs.scenario.gyro_noise_radps)


def test_rejects_inclination_below_station_latitude() -> None:
    with pytest.raises(ValueError):
        DemoInputs(DemoScenario(inclination_rad=np.radians(30.0)))
