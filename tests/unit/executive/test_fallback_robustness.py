"""The code that runs when params are bad must not raise on bad params.

FDIR, SAFE, the reset check and the state manager are the fallback path: they
are what handles a corrupt or invalid param. If a garbage value crashed them
the fallback would be the failure. Every field is replaced by each garbage
value in turn, and a full tick of that path must complete.
"""
from dataclasses import fields, replace
from types import SimpleNamespace

import numpy as np
import pytest

from cloversat.config.executive_params import ExecutiveParams, FdirLimits, WatchdogTaskParams
from cloversat.datatypes.command_types import Mode, ModeCommand, SubMode
from cloversat.datatypes.health_types import HealthReport, TaskHealth
from cloversat.datatypes.sample_types import Sample
from cloversat.datatypes.state_types import PersistedState
from cloversat.executive.fault_containment import ActionResult, Reading
from cloversat.executive.fdir_checks import FdirChecks, FdirFlags
from cloversat.executive.heartbeat import Heartbeat
from cloversat.executive.param_checks import params_checksum
from cloversat.executive.safe_mode import SafeMode
from cloversat.executive.state_manager import ModeHandler, StateManager, executive_reset_required
from cloversat.executive.watchdog_supervisor import WatchdogSupervisor

GARBAGE = [None, "x", -1, 0, float("nan"), float("inf"), [], {}, True, object()]
GOOD = ExecutiveParams()
ESTIMATE = SimpleNamespace(
    attitude_valid=True, rates_valid=True, wheels_valid=True, h_wheels_body=np.zeros(3)
)


def garbage_params():
    return list(_garbage_params())


def _garbage_params():
    for f in fields(ExecutiveParams):
        for g in GARBAGE:
            yield pytest.param(replace(GOOD, **{f.name: g}), id=f"{f.name}={g!r}"[:60])
    for f in fields(FdirLimits):
        for g in GARBAGE:
            limits = replace(FdirLimits(), **{f.name: g})
            yield pytest.param(replace(GOOD, fdir_limits=limits), id=f"fdir_limits.{f.name}={g!r}"[:60])
    for f in fields(WatchdogTaskParams):
        for g in GARBAGE:
            entry = replace(WatchdogTaskParams(critical=True), **{f.name: g})
            yield pytest.param(replace(GOOD, watchdog={"control": entry}), id=f"watchdog.{f.name}={g!r}"[:60])


class Idle(ModeHandler):
    def __init__(self, mode):
        self.mode = mode

    def enter(self, t):
        pass

    def step(self, estimate, flags, t):
        return ModeCommand(mode=self.mode)

    def next_mode(self, estimate, flags, t):
        return None

    def exit(self, t):
        pass


@pytest.mark.parametrize("params", garbage_params())
def test_fdir_never_raises_on_a_bad_param(params):
    health = HealthReport(
        t=0.0,
        bus_voltage=3.9,
        tasks={"control": TaskHealth.STALLED, "mystery": TaskHealth.STALLED},
    )
    for with_context in (False, True):
        fdir = FdirChecks(params)
        if with_context:
            fdir.set_boot_context(PersistedState(recent_reset_times=[1.0, 2.0, 3.0]), params_checksum(GOOD), 0.0)
        for mode in Mode:
            for t in (0.0, 100.0):
                assert fdir.evaluate(health, ESTIMATE, t, mode).valid is True


@pytest.mark.parametrize("params", garbage_params())
def test_fdir_containment_never_raises_on_a_bad_param(params):
    fdir = FdirChecks(params)
    health = HealthReport(t=0.0, bus_voltage=3.9)
    channels = list(FdirChecks(GOOD)._containment.channels)
    for mode in Mode:
        for i in range(8):
            t = float(i)
            bad = {"vn100.mag", "wheels.roll", "wheels.pitch"} if i > 2 else set()
            obs = {q: Reading(t, valid=q not in bad, value=(t,)) for q in channels}
            flags = fdir.evaluate(health, ESTIMATE, t, mode, SubMode.SUN_POINT, obs, [ActionResult(1, "vn100", "init", True)])
            assert flags.valid


class Dog:
    def kick(self):
        pass


class Health:
    def read_power(self):
        return Sample({"bus_voltage_v": 3.9}, 0.0, True)

    read_temps = read_panel_currents = read_power


@pytest.mark.parametrize("params", garbage_params())
def test_watchdog_and_heartbeat_never_raise_on_a_bad_param(params):
    supervisor = WatchdogSupervisor(params, Dog())
    heartbeat = Heartbeat(params, Health(), supervisor)
    supervisor.check_in("control", 0.0)
    assert heartbeat.collect(0.0).tasks
    assert supervisor.kick_if_healthy(0.0) is True
    heartbeat.close()


@pytest.mark.parametrize("params", garbage_params())
def test_safe_never_raises_on_a_bad_param(params):
    safe = SafeMode(params)
    clear = FdirFlags(valid=True)
    safe.enter(0.0)
    for t in (1.0, 10.0, 1000.0, 100_000.0):
        safe.next_mode(ESTIMATE, clear, t)
        try:
            safe.step(ESTIMATE, clear, t)
        except NotImplementedError:
            # Sun-seek is a placeholder until it is built. Remove this
            # exception when it is (see docs/finalization_checklist.md).
            pass


@pytest.mark.parametrize("params", garbage_params())
def test_reset_check_and_state_manager_never_raise_on_a_bad_param(params):
    assert isinstance(executive_reset_required(50, params), bool)
    handlers = {m: Idle(m) for m in Mode}
    sm = StateManager(params, handlers, Mode.DETUMBLE)
    sm.step(ESTIMATE, FdirFlags(valid=True, force_safe=True), 0.0)
    assert sm.mode is Mode.SAFE
