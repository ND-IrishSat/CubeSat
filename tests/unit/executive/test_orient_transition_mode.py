import numpy as np
import pytest

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.command_types import Mode
from cloversat.datatypes.state_types import StateEstimate
from cloversat.executive.fdir_checks import FdirFlags
from cloversat.executive.orient_transition_mode import OrientTransitionMode

PARAMS = ExecutiveParams(
    detumble_hold_s=5.0, pointing_error_tolerance=np.radians(3.0), rate_tolerance=np.radians(30.0)
)
FLAGS = FdirFlags(valid=True)


def estimate(rate_deg=0.0, attitude_valid=True, orbit_valid=True):
    return StateEstimate(
        t=0.0, q=np.array([1.0, 0, 0, 0]), omega_body=np.array([0.0, np.radians(rate_deg), 0.0]),
        gyro_bias_body=np.zeros(3), r_eci=np.zeros(3), v_eci=np.zeros(3), h_wheels_body=np.zeros(3),
        in_eclipse=False, attitude_valid=attitude_valid, rates_valid=True, orbit_valid=orbit_valid,
    )


class Sun:
    def __init__(self, deg):
        self.deg = deg

    def __call__(self, est):
        return None if self.deg is None else np.radians(self.deg)


def run(mode, t0, t1, **kw):
    t, nxt = t0, None
    while t < t1 - 1e-9 and nxt is None:
        t += 0.1
        nxt = mode.next_mode(estimate(**kw), FLAGS, t)
    return t, nxt


def test_exits_to_operational_once_the_sun_error_holds_inside_tolerance():
    sun = Sun(90.0)
    mode = OrientTransitionMode(PARAMS, sun_error=sun)
    mode.enter(0.0)
    assert mode.step(estimate(), FLAGS, 0.0).mode is Mode.ORIENT_TRANSITION
    assert run(mode, 0.0, 30.0, rate_deg=8.0)[1] is None  # slewing fast is normal
    sun.deg = 1.0
    t, nxt = run(mode, 30.0, 40.0)
    assert nxt is Mode.OPERATIONAL and mode.reason == "sun acquired" and 34.9 < t < 35.2


def test_needs_valid_attitude_orbit_and_a_sun_error():
    for kw, deg in (({"attitude_valid": False}, 1.0), ({"orbit_valid": False}, 1.0), ({}, None)):
        mode = OrientTransitionMode(PARAMS, sun_error=Sun(deg))
        mode.enter(0.0)
        assert run(mode, 0.0, 20.0, **kw)[1] is None


def test_lost_control_goes_back_to_detumble():
    mode = OrientTransitionMode(PARAMS, sun_error=Sun(50.0))
    mode.enter(0.0)
    assert mode.next_mode(estimate(rate_deg=40.0), FLAGS, 0.1) is Mode.DETUMBLE
    assert mode.reason == "lost control"


def test_missing_params_are_rejected():
    with pytest.raises(ValueError):
        OrientTransitionMode(ExecutiveParams())
