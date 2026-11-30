import numpy as np
import pytest

from cloversat.control.momentum_dump_law import (
    DUMP_STATE_TRANSITIONS,
    DumpState,
    dump_wheel_torque,
    momentum_dump_dipole,
    next_dump_state,
)

B = np.array([0.0, 0.0, 3e-5])
IDLE, DUMPING = DumpState.IDLE, DumpState.DUMPING


# --- dipole ---


def test_dipole_value():
    m = momentum_dump_dipole(B, np.array([0.002, 0.0, 0.0]), gain=0.01)
    # k (h x B) / |B|^2 = 0.01 * (x cross z) * 0.002 / 3e-5 = -y * 0.6667
    np.testing.assert_allclose(m, [0.0, -0.01 * 0.002 / 3e-5, 0.0])
    assert m.shape == (3,) and m.dtype == np.float64


@pytest.mark.parametrize("seed", range(20))
def test_torque_is_minus_k_times_the_momentum_normal_to_the_field(seed):
    rng = np.random.default_rng(seed)
    field = rng.normal(size=3) * 3e-5
    h = rng.normal(size=3) * 1e-3
    torque = np.cross(momentum_dump_dipole(field, h, 0.02), field)
    unit = field / np.linalg.norm(field)
    np.testing.assert_allclose(torque, -0.02 * (h - np.dot(h, unit) * unit), atol=1e-15)
    assert np.dot(torque, h) <= 0                      # it removes momentum, never adds


def test_momentum_along_the_field_cannot_be_dumped():
    np.testing.assert_allclose(momentum_dump_dipole(B, np.array([0.0, 0.0, 0.01]), 0.1), 0.0)


def test_zero_field_gives_zero_dipole():
    np.testing.assert_array_equal(momentum_dump_dipole(np.zeros(3), np.ones(3), 0.1), np.zeros(3))


@pytest.mark.parametrize("field, h, gain", [
    (np.ones(2), np.ones(3), 0.1),
    (np.ones(3), np.ones(4), 0.1),
    (np.array([np.nan, 0, 0]), np.ones(3), 0.1),
    (np.ones(3), np.array([np.inf, 0, 0]), 0.1),
    (np.ones(3), np.ones(3), -0.1),
    (np.ones(3), np.ones(3), float("nan")),
])
def test_bad_inputs_are_rejected(field, h, gain):
    with pytest.raises(ValueError):
        momentum_dump_dipole(field, h, gain)


# --- wheel torque ---


def test_wheel_torque_cancels_the_magnetic_torque():
    m = momentum_dump_dipole(B, np.array([0.002, -0.001, 0.0005]), 0.01)
    np.testing.assert_allclose(dump_wheel_torque(m, B) + np.cross(m, B), 0.0, atol=1e-18)


def test_no_wheel_torque_while_the_coils_are_off():
    np.testing.assert_array_equal(dump_wheel_torque(np.zeros(3), B), np.zeros(3))


# --- closed loop on rigid body + wheels, no attitude hold ---

J = np.diag([0.03, 0.025, 0.02])
ORBIT_S = 5600.0


def field_at(t):
    """A field that sweeps through all directions over an orbit."""
    a = 2 * np.pi * t / ORBIT_S
    return 3e-5 * np.array([np.cos(a), np.sin(a), 0.6 * np.sin(2 * a)])


def simulate(h0, feedforward=True, duty=1.0, duration=ORBIT_S, gain=0.003, dt=1.0, coil_error=0.0):
    """J dw/dt = m x B + tau_wheel - w x (J w + h);  dh/dt = -tau_wheel.

    RK4: once the body turns with momentum in the wheels the motion oscillates,
    which a simple Euler step blows up on.
    """
    x = np.concatenate([np.zeros(3), np.array(h0, dtype=float)])    # [w, h]
    history = []
    for i in range(int(duration / dt)):
        field = field_at(i * dt)
        coils_on = (i % 10) < duty * 10
        m = momentum_dump_dipole(field, x[3:], gain) if coils_on else np.zeros(3)
        wheel = dump_wheel_torque(m, field) if feedforward else np.zeros(3)
        actual = np.cross((1.0 + coil_error) * m, field)      # what the coils really do

        def rates(y):
            w, h = y[:3], y[3:]
            dw = np.linalg.solve(J, actual + wheel - np.cross(w, J @ w + h))
            return np.concatenate([dw, -wheel])

        k1 = rates(x)
        k2 = rates(x + dt / 2 * k1)
        k3 = rates(x + dt / 2 * k2)
        k4 = rates(x + dt * k3)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        history.append((np.linalg.norm(x[3:]), np.linalg.norm(x[:3])))
    return x[3:], x[:3], history


H0 = [0.004, -0.003, 0.002]


def test_dump_without_attitude_hold_removes_momentum_and_leaves_the_body_still():
    h, w, history = simulate(H0)
    assert np.linalg.norm(h) < 0.05 * np.linalg.norm(H0)
    assert max(rate for _, rate in history) < 1e-9
    sizes = [size for size, _ in history]
    assert all(b <= a + 1e-12 for a, b in zip(sizes, sizes[1:]))   # never grows


def test_pulsed_coils_still_work_when_the_wheel_torque_follows_them():
    h, w, _ = simulate(H0, duty=0.5, duration=2 * ORBIT_S)
    assert np.linalg.norm(h) < 0.05 * np.linalg.norm(H0) and np.linalg.norm(w) < 1e-9


def test_without_the_wheel_command_the_wheels_keep_their_momentum_and_the_body_spins():
    h, w, _ = simulate(H0, feedforward=False, duration=300.0)
    np.testing.assert_allclose(h, H0)
    assert 1e-3 < np.linalg.norm(w) < 1.0


def test_coil_error_leaves_body_rate_in_proportion():
    """The no-hold dump's limit: whatever the coils deliver differently from
    the model ends up as body rate, so attitude has to be recovered afterward."""
    rates = {}
    for error in (0.01, 0.10):
        h, w, history = simulate(H0, coil_error=error)
        assert np.linalg.norm(h) < 0.1 * np.linalg.norm(H0)       # still dumps
        rates[error] = max(rate for _, rate in history)
        # never more than the uncanceled momentum over the smallest inertia
        assert rates[error] < 2 * error * np.linalg.norm(H0) / J.diagonal().min()
    assert rates[0.10] > 5 * rates[0.01] > 0


# --- hysteresis ---


def test_table_has_both_directions():
    assert DUMP_STATE_TRANSITIONS == {IDLE: {DUMPING}, DUMPING: {IDLE}}


@pytest.mark.parametrize("state, size, expected", [
    (IDLE, 0.5, IDLE), (IDLE, 3.0, IDLE), (IDLE, 3.1, DUMPING),
    (IDLE, 2.0, IDLE), (DUMPING, 2.0, DUMPING),            # between: holds
    (DUMPING, 1.0, DUMPING), (DUMPING, 0.9, IDLE), (DUMPING, 5.0, DUMPING),
])
def test_hysteresis(state, size, expected):
    assert next_dump_state(state, np.array([0.0, size, 0.0]), h_start=3.0, h_stop=1.0) is expected


def test_uses_the_size_of_the_whole_vector():
    h = np.array([2.0, 2.0, 2.0])                          # |h| = 3.46, no axis above 3
    assert next_dump_state(IDLE, h, 3.0, 1.0) is DUMPING


@pytest.mark.parametrize("start, stop", [(1.0, 1.0), (1.0, 2.0), (1.0, -0.1), (float("nan"), 0.1), (1.0, float("nan"))])
def test_thresholds_without_a_band_are_rejected(start, stop):
    with pytest.raises(ValueError):
        next_dump_state(IDLE, np.zeros(3), start, stop)


def test_the_simulation_conserves_momentum_with_no_external_torque():
    """Checks the test rig itself: with zero gain nothing pushes from outside."""
    w0 = np.array([0.05, -0.02, 0.03])
    h = np.array(H0)
    x = np.concatenate([w0, h])
    start = np.linalg.norm(J @ w0 + h)
    for _ in range(2000):
        def rates(y):
            return np.concatenate([np.linalg.solve(J, -np.cross(y[:3], J @ y[:3] + y[3:])), np.zeros(3)])
        k1 = rates(x); k2 = rates(x + k1 / 2); k3 = rates(x + k2 / 2); k4 = rates(x + k3)
        x = x + (k1 + 2 * k2 + 2 * k3 + k4) / 6
    assert np.linalg.norm(J @ x[:3] + x[3:]) == pytest.approx(start, rel=1e-4)


def test_dump_active_matches_the_state_hysteresis():
    from cloversat.control.momentum_dump_law import dump_active

    low, mid, high = np.array([0.0, 0.0, 1e-4]), np.array([0.0, 0.0, 5e-4]), np.array([0.0, 0.0, 9e-4])
    assert not dump_active(mid, False, h_start=8e-4, h_stop=2e-4)
    assert dump_active(high, False, h_start=8e-4, h_stop=2e-4)
    assert dump_active(mid, True, h_start=8e-4, h_stop=2e-4)
    assert not dump_active(low, True, h_start=8e-4, h_stop=2e-4)
