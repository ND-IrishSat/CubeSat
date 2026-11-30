from dataclasses import replace

import pytest

from cloversat.config.executive_params import ExecutiveParams, WatchdogTaskParams
from cloversat.datatypes.health_types import TaskHealth as H
from cloversat.devices.interfaces.watchdog_interface import WatchdogInterface
from cloversat.executive.watchdog_supervisor import WatchdogSupervisor

P = ExecutiveParams(
    watchdog={
        "control": WatchdogTaskParams(deadline_s=1.0, stall_after_s=3.0, critical=True),
        "telemetry": WatchdogTaskParams(deadline_s=2.0, stall_after_s=10.0),
    }
)


class FakeWatchdog(WatchdogInterface):
    def __init__(self, fail=False):
        self.kicks, self.fail = 0, fail

    def init(self):
        pass

    def self_test(self):
        raise NotImplementedError

    def kick(self):
        if self.fail:
            raise OSError("no device")
        self.kicks += 1

    def get_rtc_time(self):
        raise NotImplementedError


def make(params=P, **kw):
    dog = FakeWatchdog(**kw)
    return WatchdogSupervisor(params, dog), dog


def test_a_task_is_timed_from_first_sight_before_its_first_check_in():
    sup, _ = make()
    assert sup.update(100.0) == {"control": H.ON_TIME, "telemetry": H.ON_TIME}
    assert sup.update(104.0)["control"] is H.STALLED


@pytest.mark.parametrize("age, expected", [(0.5, H.ON_TIME), (1.0, H.ON_TIME), (1.1, H.LATE),
                                           (3.0, H.LATE), (3.1, H.STALLED)])
def test_health_follows_the_time_since_the_last_check_in(age, expected):
    sup, _ = make()
    sup.check_in("control", 10.0)
    assert sup.update(10.0 + age)["control"] is expected


def test_checking_in_again_recovers_a_stalled_task():
    sup, _ = make()
    sup.check_in("control", 0.0)
    assert sup.update(10.0)["control"] is H.STALLED
    sup.check_in("control", 10.0)
    assert sup.update(10.0)["control"] is H.ON_TIME


def test_kicks_while_everything_checks_in():
    sup, dog = make()
    for t in range(20):
        sup.check_in("control", float(t))
        sup.check_in("telemetry", float(t))
        assert sup.kick_if_healthy(float(t)) is True
    assert dog.kicks == 20


def test_stalled_critical_task_stops_kicks_and_recovery_resumes_them():
    sup, dog = make()
    sup.check_in("control", 0.0)
    assert sup.kick_if_healthy(2.0)                  # only LATE
    assert not sup.kick_if_healthy(4.0)
    assert dog.kicks == 1
    sup.check_in("control", 5.0)
    assert sup.kick_if_healthy(5.0)                  # nothing latches


def test_stalled_non_critical_task_keeps_the_kicks_going():
    sup, _ = make()
    sup.check_in("telemetry", 0.0)
    sup.check_in("control", 100.0)
    assert sup.update(100.0)["telemetry"] is H.STALLED
    assert sup.kick_if_healthy(100.0)


def test_a_reset_request_stops_kicks_even_when_healthy():
    sup, dog = make()
    sup.check_in("control", 0.0)
    assert not sup.kick_if_healthy(0.0, reset_requested=True) and dog.kicks == 0
    assert sup.kick_if_healthy(0.0)


def test_a_failing_kick_is_counted_not_raised():
    sup, _ = make(fail=True)
    assert sup.kick_if_healthy(0.0) is False and sup.kick_failures == 1


def test_unknown_task_is_remembered_and_not_supervised():
    sup, _ = make()
    sup.check_in("typo", 0.0)
    assert sup.unknown_check_ins == {"typo"} and "typo" not in sup.update(0.0)


def test_corrupting_the_live_params_does_not_change_supervision():
    params = replace(P, watchdog=dict(P.watchdog))
    sup, _ = make(params)
    params.watchdog.clear()
    assert set(sup.update(0.0)) == {"control", "telemetry"}


@pytest.mark.parametrize("bad", [
    None, {}, "x",
    {"control": WatchdogTaskParams(deadline_s=5.0, stall_after_s=1.0, critical=True)},
    {"control": WatchdogTaskParams(critical=False)},
])
def test_unusable_table_falls_back_to_the_default_supervision(bad):
    sup, _ = make(replace(P, watchdog=bad))
    assert set(sup.update(0.0)) == set(ExecutiveParams().watchdog)
    assert sup.kick_if_healthy(0.0)
