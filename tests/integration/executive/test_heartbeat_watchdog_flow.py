"""Heartbeat -> FDIR -> state manager -> supervisor -> hardware watchdog.

The hardware watchdog is simulated: it "resets the computer" if it goes
``HW_TIMEOUT_S`` without a kick. Each loop iteration is one heartbeat period.
"""
from types import SimpleNamespace

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.command_types import Mode, ModeCommand
from cloversat.datatypes.sample_types import Sample
from cloversat.datatypes.state_types import PersistedState
from cloversat.devices.interfaces.health_interface import HealthInterface
from cloversat.devices.interfaces.watchdog_interface import WatchdogInterface
from cloversat.executive.fdir_checks import FdirChecks, SafeReason
from cloversat.executive.heartbeat import Heartbeat
from cloversat.executive.param_checks import params_checksum
from cloversat.executive.safe_mode import SafeMode
from cloversat.executive.state_manager import ModeHandler, StateManager, executive_reset_required
from cloversat.executive.watchdog_supervisor import WatchdogSupervisor

HW_TIMEOUT_S = 10.0


class HardwareWatchdog(WatchdogInterface):
    def __init__(self):
        self.now, self.last_kick = 0.0, 0.0

    def init(self):
        pass

    def self_test(self):
        raise NotImplementedError

    def kick(self):
        self.last_kick = self.now

    def get_rtc_time(self):
        raise NotImplementedError

    @property
    def expired(self):
        return self.now - self.last_kick > HW_TIMEOUT_S


class Health(HealthInterface):
    def __init__(self):
        self.now, self.volts, self.valid = 0.0, 3.9, True

    def init(self):
        pass

    def self_test(self):
        raise NotImplementedError

    def read_power(self):
        return Sample({"bus_voltage_v": self.volts, "bus_current_a": 0.3}, self.now, self.valid)

    def read_temps(self):
        return Sample({}, self.now, True)

    def read_panel_currents(self):
        return Sample({}, self.now, True)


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


class BrokenSafe(SafeMode):
    def step(self, estimate, flags, t):
        raise RuntimeError("safe is broken")


class Computer:
    def __init__(self, params=None, initial=Mode.DETUMBLE, safe=None):
        self.p = params or ExecutiveParams()
        self.dog, self.health = HardwareWatchdog(), Health()
        self.supervisor = WatchdogSupervisor(self.p, self.dog)
        self.heartbeat = Heartbeat(self.p, self.health, self.supervisor)
        self.fdir = FdirChecks(self.p)
        self.fdir.set_boot_context(PersistedState(), params_checksum(self.p), 0.0)
        handlers = {m: Idle(m) for m in Mode}
        handlers[Mode.SAFE] = safe or SafeMode(self.p)
        self.sm = StateManager(self.p, handlers, initial)
        self.estimate = SimpleNamespace(attitude_valid=True, rates_valid=True)
        self.t, self.alive = 0.0, {"control", "telemetry", "slow_io"}
        self.reset_at = None
        self.flags = None

    def run(self, seconds):
        """One heartbeat per second until time runs out or the hardware resets us."""
        for _ in range(int(seconds)):
            if self.reset_at is not None:
                return
            self.dog.now = self.health.now = self.t
            for task in self.alive:
                self.supervisor.check_in(task, self.t)
            report = self.heartbeat.collect(self.t)
            self.flags = self.fdir.evaluate(report, self.estimate, self.t, self.sm.mode)
            if "control" in self.alive:
                self.sm.step(self.estimate, self.flags, self.t)
            reset = self.flags.reset_requested or executive_reset_required(self.sm.consecutive_fault_ticks, self.p)
            self.supervisor.kick_if_healthy(self.t, reset_requested=reset)
            if self.dog.expired:
                self.reset_at = self.t
            self.t += 1.0


def test_a_healthy_computer_runs_without_resetting():
    c = Computer()
    c.run(600)
    assert c.reset_at is None and c.sm.mode is Mode.DETUMBLE and c.flags.faults == []


def test_a_hung_control_loop_resets_within_the_expected_time():
    c = Computer()
    c.run(20)
    c.alive.remove("control")                       # hung from t=20; last check-in t=19
    c.run(100)
    limit = c.p.watchdog["control"].stall_after_s + c.p.heartbeat_period_s + HW_TIMEOUT_S
    assert c.reset_at is not None and c.reset_at - 19.0 <= limit + 1
    assert SafeReason.CRITICAL_FAULT in c.flags.safe_reasons


def test_a_brief_control_stall_does_not_reset():
    c = Computer()
    c.run(20)
    c.alive.remove("control")
    c.run(5)
    c.alive.add("control")
    c.run(100)
    assert c.reset_at is None


def test_a_dead_non_critical_task_is_reported_but_changes_nothing():
    c = Computer()
    c.alive.remove("telemetry")
    c.run(200)
    assert c.reset_at is None and c.sm.mode is Mode.DETUMBLE
    assert "stalled:telemetry" in c.flags.faults


def test_corrupted_params_enter_safe_and_then_reset():
    c = Computer()
    c.run(10)
    c.p.control_period_s = 0.123                    # changed in memory after boot
    c.run(100)
    assert c.sm.mode is Mode.SAFE and c.reset_at is not None
    assert c.reset_at - 10.0 <= HW_TIMEOUT_S + 1


def test_a_broken_safe_mode_resets():
    p = ExecutiveParams()
    c = Computer(p, initial=Mode.SAFE, safe=BrokenSafe(p))
    c.run(100)
    assert c.reset_at is not None
    assert c.reset_at <= p.handler_fault_reset_ticks + HW_TIMEOUT_S + 1


def test_a_dead_health_sensor_does_not_reset_the_computer():
    c = Computer()
    c.health.valid = False
    c.run(200)
    assert c.reset_at is None and c.sm.mode is Mode.DETUMBLE
    assert "bus_voltage_invalid" in c.flags.faults and any("health:power" in f for f in c.flags.faults)


def test_low_voltage_reaches_safe_through_the_heartbeat():
    c = Computer()
    c.health.volts = c.p.fdir_limits.low_power_enter_v - 0.1
    c.run(5)
    assert c.sm.mode is Mode.SAFE and c.reset_at is None
