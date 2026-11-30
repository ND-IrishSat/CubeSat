import numpy as np
import pytest

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.command_types import Mode
from cloversat.datatypes.state_types import StateEstimate
from cloversat.executive.detumble_mode import DetumbleMode
from cloversat.executive.fdir_checks import FdirFlags

PARAMS = ExecutiveParams(detumble_rate_threshold=np.radians(0.5), detumble_hold_s=5.0)
FLAGS = FdirFlags(valid=True)


def estimate(rate_deg, valid=True):
    return StateEstimate(
        t=0.0, q=np.array([1.0, 0, 0, 0]), omega_body=np.array([np.radians(rate_deg), 0.0, 0.0]),
        gyro_bias_body=np.zeros(3), r_eci=np.zeros(3), v_eci=np.zeros(3), h_wheels_body=np.zeros(3),
        in_eclipse=False, rates_valid=valid,
    )


def run(mode, t0, t1, rate, valid=True):
    t, nxt = t0, None
    while t < t1 - 1e-9 and nxt is None:
        t += 0.1
        nxt = mode.next_mode(estimate(rate, valid), FLAGS, t)
    return t, nxt


def test_step_commands_detumble_with_no_target():
    command = DetumbleMode(PARAMS).step(estimate(3.0), FLAGS, 0.0)
    assert command.mode is Mode.DETUMBLE and command.target is None and command.submode is None


def test_exits_only_after_rates_stay_low_for_the_hold_time():
    mode = DetumbleMode(PARAMS)
    mode.enter(0.0)
    assert run(mode, 0.0, 30.0, rate=2.0)[1] is None
    t, nxt = run(mode, 30.0, 40.0, rate=0.2)
    assert nxt is Mode.ORIENT_TRANSITION and 34.9 < t < 35.2
    assert mode.stable and mode.reason == "rates low"


def test_a_spike_or_invalid_rates_restart_the_hold():
    mode = DetumbleMode(PARAMS)
    mode.enter(0.0)
    assert run(mode, 0.0, 4.0, rate=0.2)[1] is None
    assert run(mode, 4.0, 4.1, rate=2.0)[1] is None
    assert run(mode, 4.1, 8.0, rate=0.2)[1] is None  # only 3.9 s of the new run
    assert run(mode, 8.0, 8.1, rate=0.2, valid=False)[1] is None
    assert run(mode, 8.1, 12.0, rate=0.2)[1] is None


def test_enter_resets_the_timer():
    mode = DetumbleMode(PARAMS)
    run(mode, 0.0, 4.0, rate=0.2)
    mode.enter(4.0)
    assert run(mode, 4.0, 8.0, rate=0.2)[1] is None


def test_missing_params_are_rejected():
    with pytest.raises(ValueError):
        DetumbleMode(ExecutiveParams())
    with pytest.raises(ValueError):
        DetumbleMode(ExecutiveParams(detumble_rate_threshold=0.0, detumble_hold_s=5.0))
