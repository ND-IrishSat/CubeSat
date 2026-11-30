import sys
from pathlib import Path

import numpy as np
import pytest

# tools/ is not an installed package; make the repo root importable for this test.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.config.demo_profile import build_demo_config  # noqa: E402
from cloversat.config.estimation_params import EstimationParams  # noqa: E402
from cloversat.devices.interfaces.gps_interface import GpsInterface  # noqa: E402
from cloversat.devices.interfaces.gyro_interface import GyroInterface  # noqa: E402
from cloversat.devices.interfaces.sun_sensor_interface import SunSensorInterface  # noqa: E402
from cloversat.estimation.sun_conditioning import condition_sun  # noqa: E402
from cloversat.geometry.quaternion import error_quaternion, rotate_vector  # noqa: E402
from tools.demo.inputs import DemoInputs  # noqa: E402
from tools.demo.physics import DemoPhysics  # noqa: E402
from tools.demo.sensors import DemoGps, DemoGyro, DemoSunSensor, fix_to_eci  # noqa: E402


@pytest.fixture
def world() -> tuple[DemoPhysics, DemoInputs]:
    sc = build_demo_config().spacecraft
    axis = np.array([0.0, 0.6, 0.8])
    q0 = np.concatenate(([np.cos(0.4)], np.sin(0.4) * axis))
    physics = DemoPhysics(
        inertia_body=sc.inertia_body,
        wheel_inertia=sc.wheels[0].spin_axis_inertia,
        wheel_matrix=sc.wheel_matrix,
        wheel_max_speed=sc.wheels[0].max_speed,
        q0=q0,
        omega0_body=np.array([0.01, -0.02, 0.005]),
    )
    for _ in range(50):  # move off t = 0 so time stamps and Earth rotation are exercised
        physics.step(np.zeros(3), 0.1)
    return physics, DemoInputs()


def _angle(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))


@pytest.mark.parametrize(
    "cls, interface",
    [(DemoGyro, GyroInterface), (DemoGps, GpsInterface), (DemoSunSensor, SunSensorInterface)],
)
def test_shims_implement_real_interfaces(world, cls, interface) -> None:
    sensor = cls(*world)
    sensor.init()

    assert isinstance(sensor, interface)
    assert sensor.self_test().passed


def test_samples_are_stamped_with_physics_time(world) -> None:
    physics, inputs = world
    samples = [
        DemoGyro(physics, inputs).read_gyro(),
        DemoGyro(physics, inputs).read_attitude(),
        DemoGps(physics, inputs).read_gps(),
        DemoSunSensor(physics, inputs).read_sun(),
        DemoSunSensor(physics, inputs).read_sun_channels(),
    ]

    for sample in samples:
        assert sample.valid
        assert sample.t == physics.t


def test_gyro_and_attitude_are_close_to_truth(world) -> None:
    physics, inputs = world
    gyro = DemoGyro(physics, inputs)

    omega = gyro.read_gyro().value
    q = gyro.read_attitude().value
    attitude_error = 2.0 * np.arccos(np.clip(abs(error_quaternion(physics.q, q)[0]), -1.0, 1.0))

    assert np.allclose(omega, physics.omega_body, atol=6.0 * inputs.scenario.gyro_noise_radps)
    assert attitude_error < 6.0 * inputs.scenario.attitude_noise_rad


def test_gps_fix_converts_back_to_true_orbit(world) -> None:
    physics, inputs = world

    fix = DemoGps(physics, inputs).read_gps().value
    r_eci, v_eci = fix_to_eci(fix, physics.t)
    r_true, v_true = inputs.orbit_truth(physics.t)

    assert np.linalg.norm(r_eci - r_true) < 6.0 * np.sqrt(3) * inputs.scenario.gps_pos_noise_m
    assert np.linalg.norm(v_eci - v_true) < 6.0 * np.sqrt(3) * inputs.scenario.gps_vel_noise_mps


def test_sun_reading_is_unit_and_close_to_truth(world) -> None:
    physics, inputs = world

    s_body = DemoSunSensor(physics, inputs).read_sun().value
    s_true = rotate_vector(physics.q, inputs.sun_eci())

    assert np.isclose(np.linalg.norm(s_body), 1.0)
    assert _angle(s_body, s_true) < 6.0 * inputs.scenario.attitude_noise_rad


def test_sun_sample_passes_flight_conditioning(world) -> None:
    physics, inputs = world
    sensor = DemoSunSensor(physics, inputs)

    sample = sensor.read_sun()
    intensity = sensor.read_sun_channels().value[0]
    conditioned = condition_sun(sample, intensity, in_eclipse=False, params=EstimationParams())

    assert conditioned.valid
    assert np.isclose(np.linalg.norm(conditioned.value), 1.0)
    assert np.allclose(conditioned.value, sample.value)


def test_magnetometer_reads_the_field_in_body_frame(world) -> None:
    from cloversat.devices.interfaces.mag_interface import MagInterface
    from tools.demo.sensors import DemoMagnetometer

    physics, inputs = world
    mag = DemoMagnetometer(physics, inputs)
    mag.init()
    assert isinstance(mag, MagInterface) and mag.self_test().passed
    sample = mag.read_mag()
    r_eci, _ = inputs.orbit_truth(physics.t)
    truth = rotate_vector(physics.q, inputs.mag_field_eci(physics.t, r_eci))
    assert sample.valid and sample.t == physics.t
    np.testing.assert_allclose(sample.value, truth, atol=5 * inputs.scenario.mag_noise_t)
    assert 18e-6 < np.linalg.norm(truth) < 60e-6
