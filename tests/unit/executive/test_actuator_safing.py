import threading
import time
from dataclasses import replace

import pytest

from cloversat.config.executive_params import ExecutiveParams
from cloversat.executive.actuator_safing import STARTUP_REQUEST_ID, safe_actuators

P = replace(ExecutiveParams(), startup_safe_timeout_s=0.1, startup_safe_attempts=3)


class Act:
    def __init__(self, init_fails=0, safe_fails=0, log=None, name="a"):
        self.init_fails, self.safe_fails, self.calls = init_fails, safe_fails, []
        self.log, self.name = log if log is not None else [], name

    def init(self):
        self.calls.append("init")
        if self.init_fails:
            self.init_fails -= 1
            raise OSError("i2c nack")

    def safe(self):
        self.calls.append("safe")
        self.log.append(self.name)
        if self.safe_fails:
            self.safe_fails -= 1
            raise OSError("i2c nack")


def test_every_actuator_is_initialized_then_safed_in_order():
    log = []
    acts = {n: Act(log=log, name=n) for n in ("deployable", "wheels", "torquers")}
    results = safe_actuators(acts, P)
    assert log == ["deployable", "wheels", "torquers"]
    assert all(a.calls == ["init", "safe"] for a in acts.values())
    assert [(r.subsystem, r.action, r.ok, r.request_id) for r in results] == [
        (n, "safe", True, STARTUP_REQUEST_ID) for n in acts
    ]


def test_safe_is_tried_even_if_init_raises():
    a = Act(init_fails=99)
    (r,) = safe_actuators({"wheels": a}, P)
    assert r.ok and "init raised" in r.detail and a.calls == ["init", "safe"]


def test_a_transient_failure_is_retried():
    a = Act(safe_fails=2)
    (r,) = safe_actuators({"wheels": a}, P)
    assert r.ok and a.calls.count("safe") == 3


def test_a_persistent_failure_is_reported_and_the_rest_still_get_safed():
    bad, good = Act(safe_fails=99), Act()
    results = safe_actuators({"wheels": bad, "torquers": good}, P)
    assert [r.ok for r in results] == [False, True] and "safe raised" in results[0].detail
    assert bad.calls.count("safe") == 3


def test_a_hung_actuator_is_abandoned_once_and_the_rest_still_get_safed():
    release = threading.Event()

    class Hung(Act):
        def safe(self):
            self.calls.append("safe")
            release.wait(5)

    hung, good = Hung(), Act()
    started = time.time()
    results = safe_actuators({"wheels": hung, "torquers": good}, P)
    assert time.time() - started < 1.0
    assert [(r.ok, r.detail) for r in results] == [(False, "timeout"), (True, "")]
    assert hung.calls.count("safe") == 1
    release.set()


@pytest.mark.parametrize("bad", [None, "x", 0, -1, float("nan"), float("inf"), []])
def test_bad_params_fall_back_to_defaults(bad):
    p = replace(ExecutiveParams(), startup_safe_timeout_s=bad, startup_safe_attempts=bad)
    a = Act(safe_fails=1)
    (r,) = safe_actuators({"wheels": a}, p)
    assert r.ok


def test_no_actuators_is_fine():
    assert safe_actuators({}, P) == []
