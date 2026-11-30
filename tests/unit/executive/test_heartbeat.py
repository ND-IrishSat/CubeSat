import math
import threading
import time
from dataclasses import replace

import pytest

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.health_types import TaskHealth
from cloversat.datatypes.sample_types import Sample
from cloversat.devices.interfaces.health_interface import HealthInterface
from cloversat.executive.heartbeat import Heartbeat

P = replace(ExecutiveParams(), health_read_timeout_s=0.05)


class Supervisor:
    def update(self, t):
        return {"control": TaskHealth.ON_TIME}


class FakeHealth(HealthInterface):
    """Each reading is a function of the report time, so tests can vary it."""

    def __init__(self):
        self.t = 0.0
        self.power = lambda: Sample({"bus_voltage_v": 3.9, "bus_current_a": 0.4}, self.t, True)
        self.temps = lambda: Sample({"battery": 290.0}, self.t, True)
        self.panels = lambda: Sample({"x+": 0.1}, self.t, True)

    def init(self):
        pass

    def self_test(self):
        raise NotImplementedError

    def read_power(self):
        return self.power()

    def read_temps(self):
        return self.temps()

    def read_panel_currents(self):
        return self.panels()


@pytest.fixture
def rig():
    health = FakeHealth()
    hb = Heartbeat(P, health, Supervisor())
    yield hb, health
    hb.close()


def collect(hb, health, t=0.0):
    health.t = t
    return hb.collect(t)


def test_report_carries_readings_and_task_health(rig):
    r = collect(*rig, t=5.0)
    assert (r.t, r.bus_voltage, r.bus_current) == (5.0, 3.9, 0.4)
    assert r.temperatures == {"battery": 290.0} and r.panel_currents == {"x+": 0.1}
    assert r.tasks == {"control": TaskHealth.ON_TIME} and r.errors == []


@pytest.mark.parametrize("sample, why", [
    (Sample({"bus_voltage_v": 3.9}, 0.0, False), "invalid"),
    (Sample({"bus_voltage_v": 3.9}, -100.0, True), "stale"),
    (Sample({"bus_voltage_v": 3.9}, 100.0, True), "stale"),
    (Sample({"bus_voltage_v": 3.9}, float("nan"), True), "stale"),
    (Sample([3.9], 0.0, True), "wrong shape"),
])
def test_unusable_sample_is_unknown_and_named(rig, sample, why):
    hb, health = rig
    health.power = lambda: sample
    r = hb.collect(0.0)
    assert math.isnan(r.bus_voltage) and r.errors == [f"health:power: {why}"]
    assert r.temperatures == {"battery": 290.0}      # the others are unaffected


@pytest.mark.parametrize("value", [None, "3.9", float("inf"), True])
def test_non_numeric_voltage_is_nan(rig, value):
    hb, health = rig
    health.power = lambda: Sample({"bus_voltage_v": value}, 0.0, True)
    assert math.isnan(hb.collect(0.0).bus_voltage)


def test_missing_rail_key_is_nan(rig):
    hb, health = rig
    health.power = lambda: Sample({"other": 1.0}, 0.0, True)
    assert math.isnan(hb.collect(0.0).bus_voltage)


def test_a_failed_reading_is_never_replaced_by_an_old_value(rig):
    hb, health = rig
    assert collect(hb, health, 0.0).bus_voltage == 3.9
    health.power = lambda: Sample({"bus_voltage_v": 3.9}, 1.0, False)
    assert math.isnan(collect(hb, health, 1.0).bus_voltage)


def test_a_raising_driver_is_reported_not_raised(rig):
    hb, health = rig

    def boom():
        raise OSError("i2c")

    health.temps = boom
    r = collect(hb, health)
    assert r.temperatures == {} and "i2c" in r.errors[0] and r.bus_voltage == 3.9


def test_a_hung_read_does_not_block_and_recovers_when_it_returns(rig):
    hb, health = rig
    release = threading.Event()
    good = health.power
    health.power = lambda: (release.wait(5), good())[1]
    started = time.time()
    r = collect(hb, health, 0.0)
    assert time.time() - started < 1.0
    assert r.errors[0] == "health:power: timed out" and math.isnan(r.bus_voltage)
    assert all("still hung" in e for e in r.errors[1:])
    started = time.time()
    r = collect(hb, health, 1.0)
    assert time.time() - started < 0.04              # doesn't even wait again
    assert len(r.errors) == 3 and r.tasks             # task health still reported
    release.set()
    health.power = good
    deadline = time.time() + 2
    while time.time() < deadline:
        r = collect(hb, health, 2.0)
        if not r.errors:
            break
    assert r.errors == [] and r.bus_voltage == 3.9


@pytest.mark.parametrize("number, key", [(None, None), ("x", ""), (-1.0, 5), (float("nan"), [])])
def test_bad_params_fall_back_to_defaults(number, key):
    p = replace(ExecutiveParams(), health_read_timeout_s=number, health_stale_after_s=number, bus_voltage_key=key)
    health = FakeHealth()
    hb = Heartbeat(p, health, Supervisor())
    assert hb.collect(0.0).bus_voltage == 3.9
    hb.close()


def test_collect_still_reports_if_no_read_can_be_started():
    hb = Heartbeat(P, FakeHealth(), Supervisor())
    hb.close()                                        # submit now raises
    r = hb.collect(0.0)
    assert len(r.errors) == 3 and r.tasks and math.isnan(r.bus_voltage)
