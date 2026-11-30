import numpy as np
import pytest

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.datatypes.state_types import StateEstimate
from cloversat.executive.fdir_checks import FdirFlags
from cloversat.executive.operational_mode import OperationalMode, SubmodeInputs, SubmodeRules, select_submode
from cloversat.executive.state_manager import SUBMODE_TRANSITIONS

PARAMS = ExecutiveParams()
RULES = SubmodeRules(dump_h_start=3e-3, dump_h_stop=1e-3, gps_refix_period_s=100.0, gps_fresh_s=2.0)
FLAGS = FdirFlags(valid=True)


def inputs(visible=False, h=0.0, age=0.0):
    return SubmodeInputs(station_visible=visible, h_wheels=h, fix_age_s=age)


def test_select_submode_priorities_and_hub():
    assert select_submode(SubMode.SUN_POINT, inputs(), RULES)[0] is SubMode.SUN_POINT
    assert select_submode(SubMode.SUN_POINT, inputs(visible=True, h=9e-3, age=999), RULES)[0] is SubMode.GROUND_POINT
    assert select_submode(SubMode.SUN_POINT, inputs(h=9e-3, age=999), RULES)[0] is SubMode.MOMENTUM_DUMP
    assert select_submode(SubMode.SUN_POINT, inputs(age=101), RULES)[0] is SubMode.GPS_POINT
    assert select_submode(SubMode.GROUND_POINT, inputs(), RULES)[0] is SubMode.SUN_POINT
    assert select_submode(SubMode.MOMENTUM_DUMP, inputs(h=2e-3), RULES)[0] is SubMode.MOMENTUM_DUMP  # hysteresis
    assert select_submode(SubMode.MOMENTUM_DUMP, inputs(h=0.5e-3), RULES) == (SubMode.SUN_POINT, "momentum dumped")
    assert select_submode(SubMode.MOMENTUM_DUMP, inputs(visible=True, h=9e-3), RULES)[0] is SubMode.SUN_POINT
    assert select_submode(SubMode.GPS_POINT, inputs(age=150), RULES)[0] is SubMode.GPS_POINT  # still no fix
    assert select_submode(SubMode.GPS_POINT, inputs(age=0.5), RULES) == (SubMode.SUN_POINT, "GPS fix taken")
    off = SubmodeRules(dump_h_start=3e-3, dump_h_stop=1e-3)
    assert select_submode(SubMode.SUN_POINT, inputs(age=1e9), off)[0] is SubMode.SUN_POINT
    for sub in SubMode:
        for kw in ({}, {"visible": True}, {"h": 9e-3}, {"age": 999}, {"age": 0.1}):
            nxt, _ = select_submode(sub, inputs(**kw), RULES)
            assert nxt is sub or nxt in SUBMODE_TRANSITIONS[sub]


class World:
    def __init__(self):
        self.visible, self.h, self.last_fix = False, 0.0, 0.0

    def estimate(self):
        return StateEstimate(
            t=0.0, q=np.array([1.0, 0, 0, 0]), omega_body=np.zeros(3), gyro_bias_body=np.zeros(3),
            r_eci=np.zeros(3), v_eci=np.zeros(3), h_wheels_body=np.array([0.0, 0.0, self.h]),
            in_eclipse=False, attitude_valid=True, rates_valid=True, orbit_valid=True, wheels_valid=True,
        )


def make(world):
    return OperationalMode(
        PARAMS, RULES,
        station_visible=lambda est, t: world.visible,
        gps_fix_age=lambda t: t - world.last_fix,
    )


def run(mode, world, t0, t1):
    t, command = t0, None
    while t < t1 - 1e-9:
        t += 0.5
        command = mode.step(world.estimate(), FLAGS, t)
    return t, command


def test_cycles_through_the_pointing_modes_on_its_own():
    world = World()
    mode = make(world)
    mode.enter(0.0)
    seen = [run(mode, world, 0.0, 10.0)[1].submode]
    world.h = 5e-3
    seen.append(run(mode, world, 10.0, 11.0)[1].submode)
    world.h = 0.5e-3
    seen.append(run(mode, world, 11.0, 12.0)[1].submode)
    world.visible = True
    seen.append(run(mode, world, 12.0, 50.0)[1].submode)
    world.visible = False
    seen.append(run(mode, world, 50.0, 51.0)[1].submode)
    seen.append(run(mode, world, 51.0, 102.0)[1].submode)  # fix age passes 100 s
    world.last_fix = 110.0  # the receiver locks
    _, command = run(mode, world, 102.0, 111.0)
    seen.append(command.submode)
    assert seen == [SubMode.SUN_POINT, SubMode.MOMENTUM_DUMP, SubMode.SUN_POINT, SubMode.GROUND_POINT,
                    SubMode.SUN_POINT, SubMode.GPS_POINT, SubMode.SUN_POINT]
    assert command.mode is Mode.OPERATIONAL and mode.reason == "GPS fix taken"


def test_gps_point_waits_for_a_real_fix_and_operational_never_leaves_by_itself():
    world = World()
    mode = make(world)
    mode.enter(0.0)
    _, command = run(mode, world, 0.0, 300.0)
    assert command.submode is SubMode.GPS_POINT  # the receiver never locked
    assert mode.next_mode(world.estimate(), FLAGS, 300.0) is None


def test_bad_thresholds_are_rejected():
    with pytest.raises(ValueError):
        OperationalMode(PARAMS, SubmodeRules(dump_h_start=1e-3, dump_h_stop=2e-3), lambda e, t: False, lambda t: 0.0)
