import numpy as np

from cloversat.config.demo_profile import build_demo_config


def test_demo_config_uses_sim_backend() -> None:
    assert build_demo_config().device_backend == "sim"


def test_demo_spacecraft_shapes_and_units() -> None:
    sc = build_demo_config().spacecraft

    assert sc.inertia_body.shape == (3, 3)
    assert np.allclose(np.diag(sc.inertia_body), [0.0154, 0.0154, 0.0050], atol=1e-4)
    assert sc.wheel_matrix.shape == (3, len(sc.wheels))
    for normal in (sc.panel_normal_body, sc.comm_patch_normal_body, sc.gps_patch_normal_body):
        assert np.isclose(np.linalg.norm(normal), 1.0)


def test_demo_wheel_values_from_rawans_doc() -> None:
    wheel = build_demo_config().spacecraft.wheels[0]

    assert np.isclose(wheel.spin_axis_inertia, 4.751009e-5)
    assert np.isclose(wheel.max_speed, 556.06, atol=0.01)
    assert np.isclose(wheel.max_torque, 4.5e-4)


def test_demo_gains_are_set() -> None:
    control = build_demo_config().control

    assert np.isclose(control.kp, 1.925e-3)
    assert np.isclose(control.kd, 6.93e-3)
    assert control.max_wheel_torque == build_demo_config().spacecraft.wheels[0].max_torque
