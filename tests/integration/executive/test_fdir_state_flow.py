"""FDIR wired to the state manager, the real SAFE and BOOT modes, and persistence.

The other modes are stubs that never leave on their own, so each test drives
exactly the transition it is about. Each loop iteration is one 1 Hz tick:
FDIR evaluates the previous tick's mode, then the state manager steps.
"""
from dataclasses import replace
from types import SimpleNamespace

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.command_types import Mode, ModeCommand
from cloversat.datatypes.health_types import HealthReport, TaskHealth
from cloversat.datatypes.state_types import PersistedState
from cloversat.devices.interfaces.storage_interface import StorageInterface
from cloversat.executive.boot_mode import BootMode
from cloversat.executive.fdir_checks import FdirChecks, FdirFlags, SafeReason
from cloversat.executive.param_checks import params_checksum
from cloversat.executive.persistence import Persistence
from cloversat.executive.safe_mode import SafeMode
from cloversat.executive.state_manager import ModeHandler, StateManager, executive_reset_required

H = TaskHealth
P = ExecutiveParams()
LOW_V, GOOD_V = P.fdir_limits.low_power_enter_v - 0.1, P.fdir_limits.low_power_exit_v + 0.1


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


class FakeStorage(StorageInterface):
    def __init__(self):
        self.slots = {}

    def init(self):
        pass

    def self_test(self):
        raise NotImplementedError

    def write_copy(self, i, blob):
        self.slots[i] = blob
        return True

    def read_copy(self, i):
        return self.slots.get(i)


class Rig:
    """One executive: FDIR + StateManager with real SAFE, idle everything else."""

    def __init__(self, initial=Mode.DETUMBLE, params=P, boot=None, overrides=None):
        self.params = params
        handlers = {m: Idle(m) for m in Mode}
        handlers[Mode.SAFE] = SafeMode(params)
        if boot is not None:
            handlers[Mode.BOOT] = boot
        handlers.update(overrides or {})
        self.fdir = FdirChecks(params)
        self.sm = StateManager(params, handlers, initial)
        self.t = 0.0
        self.volts = GOOD_V
        self.tasks = {}
        self.estimate = SimpleNamespace(attitude_valid=True, rates_valid=True)

    def tick(self):
        health = HealthReport(t=self.t, bus_voltage=self.volts, tasks=dict(self.tasks))
        flags = self.fdir.evaluate(health, self.estimate, self.t, self.sm.mode)
        self.sm.step(self.estimate, flags, self.t)
        self.t += 1.0
        return flags

    def run(self, seconds):
        for _ in range(int(seconds)):
            self.tick()


def exit_time(p=P):
    return max(p.safe_min_dwell_s, p.safe_clear_hold_s) + 5


def test_low_power_forces_safe_then_returns_to_detumble_after_recovery():
    rig = Rig()
    rig.run(3)
    assert rig.sm.mode is Mode.DETUMBLE
    rig.volts = LOW_V
    rig.tick()
    assert rig.sm.mode is Mode.SAFE and rig.sm.last_transition.reason == "fdir: low_power"
    rig.run(200)
    assert rig.sm.mode is Mode.SAFE                    # still low: SAFE holds
    rig.volts = GOOD_V
    rig.run(exit_time() + 5)
    assert rig.sm.mode is Mode.DETUMBLE


def test_voltage_dithering_near_threshold_does_not_bounce_through_safe():
    rig = Rig()
    rig.volts = LOW_V
    rig.tick()
    enter = rig.params.fdir_limits.low_power_enter_v
    for i in range(300):
        rig.volts = enter + 0.05 if i % 2 else enter - 0.05   # never reaches the exit threshold
        rig.tick()
        assert rig.sm.mode is Mode.SAFE
    assert rig.sm.last_transition.to_mode is Mode.SAFE and rig.sm.last_transition.t == 0.0


def test_operational_estimator_loss_enters_safe_and_safe_still_exits():
    """The deadlock case: the estimate never recovers, yet SAFE must not be trapped."""
    rig = Rig(initial=Mode.OPERATIONAL)
    rig.run(2)
    rig.estimate = SimpleNamespace(attitude_valid=False, rates_valid=True)
    rig.tick()
    assert rig.sm.mode is Mode.SAFE
    flags = rig.tick()                                  # now evaluated in SAFE
    assert "estimator_invalid" in flags.faults and not flags.safe_reasons
    rig.run(exit_time())
    assert rig.sm.mode is Mode.DETUMBLE                 # and DETUMBLE does not check the estimator
    assert rig.tick().faults == []


def test_stalled_critical_task_holds_safe_until_it_recovers():
    rig = Rig()
    rig.tasks = {"control": H.STALLED}
    rig.run(200)
    assert rig.sm.mode is Mode.SAFE
    assert rig.sm.last_transition.t == 0.0              # entered once, never left
    rig.tasks = {"control": H.ON_TIME}
    rig.run(exit_time())
    assert rig.sm.mode is Mode.DETUMBLE


def test_stalled_non_critical_task_does_not_disturb_the_mode():
    rig = Rig()
    rig.tasks = {"telemetry": H.STALLED}
    rig.run(50)
    assert rig.sm.mode is Mode.DETUMBLE


def test_safe_does_not_exit_on_flags_fdir_has_not_evaluated_yet():
    safe = SafeMode(P)
    safe.enter(0.0)
    assert safe.next_mode(None, FdirFlags(), 10_000.0) is None


def boot_rig(resets, rtc):
    """Boot with a pre-saved reset history; hand BOOT's results to FDIR like main.py will."""
    storage = FakeStorage()
    persistence = Persistence(storage)
    persistence.save(PersistedState(recent_reset_times=list(resets)))
    boot = BootMode(P, persistence, lambda: rtc)
    rig = Rig(initial=Mode.BOOT, boot=boot)
    boot.enter(0.0)
    boot.step(None, rig.fdir.evaluate(HealthReport(t=0.0, bus_voltage=GOOD_V), rig.estimate, 0.0, Mode.BOOT), 0.0)
    rig.fdir.set_boot_context(boot.state, boot.params_checksum, rtc - 0.0)
    return rig, boot


def test_boot_loop_sends_boot_to_safe_and_fdir_holds_it_until_the_window_passes():
    rig, boot = boot_rig(resets=[900.0, 950.0], rtc=1000.0)
    assert boot.boot_loop
    rig.run(20)
    assert rig.sm.mode is Mode.SAFE
    rig.run(int(P.boot_loop_window_s))                  # window slides past the old boots
    assert rig.fdir.evaluate(
        HealthReport(t=0, bus_voltage=GOOD_V), rig.estimate, rig.t, rig.sm.mode
    ).safe_reasons == set()
    rig.run(exit_time())
    assert rig.sm.mode is Mode.DETUMBLE


def test_clean_boot_goes_to_detumble_and_stays():
    rig, boot = boot_rig(resets=[], rtc=1000.0)
    assert not boot.boot_loop
    rig.run(20)
    assert rig.sm.mode is Mode.DETUMBLE


def test_params_change_after_boot_forces_safe():
    params = replace(P)
    rig = Rig(params=params)
    rig.fdir.set_boot_context(PersistedState(), params_checksum(params), 0.0)
    rig.run(3)
    assert rig.sm.mode is Mode.DETUMBLE
    params.control_period_s = 0.5     # a bit flip or a bad runtime edit
    flags = rig.tick()
    assert rig.sm.mode is Mode.SAFE and flags.reset_requested   # safed first, then reset
    assert SafeReason.PARAMS_INVALID in rig.fdir.evaluate(
        HealthReport(t=0, bus_voltage=GOOD_V), rig.estimate, rig.t, Mode.SAFE
    ).safe_reasons


class Broken(Idle):
    """A handler whose step always raises."""

    def step(self, estimate, flags, t):
        raise RuntimeError("persistent bug")


def test_broken_detumble_cycles_through_safe_and_never_asks_for_a_reset():
    rig = Rig(overrides={Mode.DETUMBLE: Broken(Mode.DETUMBLE)})
    worst = 0
    for _ in range(1000):
        rig.tick()
        worst = max(worst, rig.sm.consecutive_fault_ticks)
        assert not executive_reset_required(rig.sm.consecutive_fault_ticks, rig.params)
    assert worst == 1
    assert rig.sm.fault_count >= 5                      # it keeps coming back
    assert len(rig.sm.fault_log) == min(rig.sm.fault_count, rig.params.handler_fault_log_size)


class BrokenSafe(SafeMode):
    def step(self, estimate, flags, t):
        raise RuntimeError("safe is broken")


def test_broken_safe_asks_for_a_reset_after_the_threshold():
    rig = Rig(initial=Mode.SAFE, overrides={Mode.SAFE: BrokenSafe(P)})
    asked = []
    for _ in range(P.handler_fault_reset_ticks + 2):
        rig.tick()
        asked.append(executive_reset_required(rig.sm.consecutive_fault_ticks, rig.params))
    assert asked.index(True) == P.handler_fault_reset_ticks - 1
    assert all(asked[P.handler_fault_reset_ticks - 1:])
