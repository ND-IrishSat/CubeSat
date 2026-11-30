import sys
from pathlib import Path

import numpy as np
import pytest

# tools/ is not an installed package; make the repo root importable for this test.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.config.demo_profile import build_demo_config  # noqa: E402
from cloversat.control.attitude_pd_law import attitude_pd_torque  # noqa: E402
from cloversat.control.wheel_allocation import allocate_wheel_torque  # noqa: E402
from cloversat.geometry.quaternion import error_quaternion, from_rotation_matrix  # noqa: E402
from tools.demo.physics import DemoPhysics  # noqa: E402

IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def _demo_physics(q0=IDENTITY, omega0=None) -> DemoPhysics:
    sc = build_demo_config().spacecraft
    return DemoPhysics(
        inertia_body=sc.inertia_body,
        wheel_inertia=sc.wheels[0].spin_axis_inertia,
        wheel_matrix=sc.wheel_matrix,
        wheel_max_speed=sc.wheels[0].max_speed,
        q0=q0,
        omega0_body=omega0,
    )


def _rz(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _angle_between(q_a: np.ndarray, q_b: np.ndarray) -> float:
    return 2.0 * np.arccos(np.clip(abs(error_quaternion(q_a, q_b)[0]), -1.0, 1.0))


def test_constant_spin_matches_exact_rotation() -> None:
    # Spin about the z principal axis with no torque: after t seconds the body
    # has turned +omega*t about z, so q (inertial -> body) = Rz(omega*t)^T.
    omega = 0.1
    physics = _demo_physics(omega0=np.array([0.0, 0.0, omega]))

    for _ in range(100):
        physics.step(np.zeros(3), 0.1)

    expected = from_rotation_matrix(_rz(omega * physics.t).T)
    assert _angle_between(physics.q, expected) < 1e-6


def test_momentum_is_conserved() -> None:
    rng = np.random.default_rng(0)
    physics = _demo_physics(omega0=np.array([0.01, -0.02, 0.03]))
    h0 = physics.total_momentum_inertial()

    for _ in range(500):
        physics.step(rng.uniform(-4e-4, 4e-4, 3), 0.05)

    assert np.allclose(physics.total_momentum_inertial(), h0, atol=1e-9)


def test_body_torque_spins_body_and_wheel_opposite_ways() -> None:
    physics = _demo_physics()

    for _ in range(10):
        physics.step(np.array([0.0, 0.0, 1e-4]), 0.1)

    assert physics.omega_body[2] > 0.0
    assert physics.wheel_speeds[2] < 0.0
    h_body = physics.inertia @ physics.omega_body
    assert np.allclose(h_body + physics.wheel_momentum_body(), 0.0, atol=1e-12)


def test_wheel_speed_limit_is_respected() -> None:
    physics = _demo_physics()

    for _ in range(2000):
        physics.step(np.array([-4.5e-4, 0.0, 0.0]), 0.1)

    assert abs(physics.wheel_speeds[0]) <= physics.wheel_max_speed
    assert np.isclose(physics.wheel_speeds[0], physics.wheel_max_speed)


def test_quaternion_stays_unit() -> None:
    physics = _demo_physics(omega0=np.array([0.3, -0.2, 0.5]))

    for _ in range(2000):
        physics.step(np.zeros(3), 0.05)

    assert np.isclose(np.linalg.norm(physics.q), 1.0)


def test_rejects_wrong_number_of_wheel_torques() -> None:
    with pytest.raises(ValueError):
        _demo_physics().step(np.zeros(4), 0.1)


def test_closed_loop_settles_on_target() -> None:
    # Full sign chain: demo params -> PD law -> allocation -> physics.
    config = build_demo_config()
    axis = np.array([1.0, 2.0, -1.0]) / np.sqrt(6.0)
    angle = np.radians(30.0)
    q0 = np.concatenate(([np.cos(angle / 2)], np.sin(angle / 2) * axis))
    physics = _demo_physics(q0=q0)

    for _ in range(1200):  # 120 s at 0.1 s
        tau_body = attitude_pd_torque(
            physics.q, IDENTITY, physics.omega_body, np.zeros(3),
            config.control.kp, config.control.kd,
        )
        tau_wheels = allocate_wheel_torque(
            tau_body, config.spacecraft.wheel_matrix, config.control.max_wheel_torque,
        )
        physics.step(tau_wheels, 0.1)

    assert _angle_between(physics.q, IDENTITY) < np.radians(0.5)
    assert np.linalg.norm(physics.omega_body) < 1e-3
    assert np.all(np.abs(physics.wheel_speeds) < physics.wheel_max_speed)


def test_external_torque_changes_total_momentum_and_wheels_can_start_spinning() -> None:
    sc = build_demo_config().spacecraft
    physics = DemoPhysics(
        inertia_body=sc.inertia_body,
        wheel_inertia=sc.wheels[0].spin_axis_inertia,
        wheel_matrix=sc.wheel_matrix,
        wheel_max_speed=sc.wheels[0].max_speed,
        q0=np.array([1.0, 0.0, 0.0, 0.0]),
        wheel_speeds0=np.array([10.0, -20.0, 30.0]),
    )
    np.testing.assert_allclose(physics.wheel_speeds, [10.0, -20.0, 30.0])
    h0 = physics.total_momentum_inertial()
    torque = np.array([0.0, 0.0, 1e-5])
    for _ in range(100):
        physics.step(np.zeros(3), 0.1, tau_ext_body=torque)
    # The body barely turns in 10 s, so inertial and body z nearly agree.
    np.testing.assert_allclose(physics.total_momentum_inertial() - h0, torque * 10.0, atol=2e-6)
