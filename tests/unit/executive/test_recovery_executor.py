import threading
import time

from cloversat.devices.interfaces.recovery_interface import RecoverableDevice
from cloversat.executive.fault_containment import ActionRequest
from cloversat.executive.recovery_executor import RecoveryExecutor


class Fake(RecoverableDevice):
    def __init__(self, **actions):
        self.actions = actions

    def recovery_actions(self):
        return self.actions


def req(i, device="imu", action="init", timeout=2.0):
    return ActionRequest(i, device, action, timeout_s=timeout)


def collect(ex, n, t=0.0, limit=2.0):
    """Poll until n results arrive; real threads, so allow a little real time."""
    got, end = [], time.time() + limit
    while len(got) < n and time.time() < end:
        got += ex.poll(t)
        time.sleep(0.001)
    return got


def test_successful_action_reports_ok_and_none_counts_as_success():
    calls = []
    ex = RecoveryExecutor({"imu": Fake(init=lambda: calls.append("init"))})   # returns None
    ex.submit(req(1), 0.0)
    (r,) = collect(ex, 1)
    assert calls == ["init"] and r.ok and r.request_id == 1 and r.subsystem == "imu" and r.action == "init"
    ex.shutdown()


def test_false_return_is_a_failure():
    ex = RecoveryExecutor({"imu": Fake(init=lambda: False)})
    ex.submit(req(1), 0.0)
    (r,) = collect(ex, 1)
    assert not r.ok and "False" in r.detail
    ex.shutdown()


def test_an_action_that_raises_is_a_failure_not_an_exception():
    def boom():
        raise OSError("port gone")

    ex = RecoveryExecutor({"imu": Fake(init=boom)})
    ex.submit(req(1), 0.0)
    (r,) = collect(ex, 1)
    assert not r.ok and "port gone" in r.detail
    ex.shutdown()


def test_unsupported_action_and_unknown_device_fail_immediately():
    ex = RecoveryExecutor({"imu": Fake(init=lambda: True), "plain": RecoverableDevice()})
    ex.submit(req(1, action="reset"), 0.0)
    ex.submit(req(2, device="nope"), 0.0)
    ex.submit(req(3, device="plain"), 0.0)
    results = {r.request_id: r for r in ex.poll(0.0)}
    assert [results[i].ok for i in (1, 2, 3)] == [False, False, False]
    assert results[1].detail == "unsupported" and results[2].detail == "unknown device"
    ex.shutdown()


def test_a_device_whose_listing_raises_fails_cleanly():
    class Bad(RecoverableDevice):
        def recovery_actions(self):
            raise RuntimeError("x")

    ex = RecoveryExecutor({"imu": Bad()})
    ex.submit(req(1), 0.0)
    (r,) = ex.poll(0.0)
    assert not r.ok
    ex.shutdown()


def test_hung_action_times_out_and_keeps_the_device_busy_until_it_returns():
    release = threading.Event()
    ex = RecoveryExecutor({"imu": Fake(init=lambda: release.wait(5), resync=lambda: True)})
    ex.submit(req(1, timeout=2.0), 0.0)
    assert ex.poll(1.0) == []                               # within the limit
    (r,) = ex.poll(3.0)
    assert not r.ok and r.detail == "timeout" and r.request_id == 1
    assert ex.poll(4.0) == []                               # reported once only
    assert ex.busy("imu")
    ex.submit(req(2, action="resync"), 4.0)
    (b,) = ex.poll(4.0)
    assert not b.ok and b.detail == "busy"
    release.set()
    deadline = time.time() + 2
    while ex.busy("imu") and time.time() < deadline:
        assert ex.poll(5.0) == []                           # the late return is not reported again
        time.sleep(0.001)
    assert not ex.busy("imu")
    ex.shutdown()


def test_one_hung_device_does_not_block_another():
    release = threading.Event()
    ex = RecoveryExecutor({"imu": Fake(init=lambda: release.wait(5)), "wheels": Fake(init=lambda: True)})
    ex.submit(req(1, device="imu"), 0.0)
    ex.submit(req(2, device="wheels"), 0.0)
    (r,) = collect(ex, 1)
    assert r.request_id == 2 and r.ok
    release.set()
    ex.shutdown()


def test_power_cycle_still_runs_while_a_driver_call_is_hung():
    release = threading.Event()
    ex = RecoveryExecutor({"imu": Fake(init=lambda: release.wait(5), power_cycle=lambda: True)})
    ex.submit(req(1), 0.0)
    ex.submit(req(2, action="power_cycle"), 0.0)
    (r,) = collect(ex, 1)
    assert r.request_id == 2 and r.ok
    release.set()
    ex.shutdown()


def test_several_axes_can_be_safed_at_once_and_a_rung_queues_behind_them():
    done = []
    gate = threading.Event()

    def first():
        gate.wait(5)
        done.append("x")

    ex = RecoveryExecutor({"t": Fake(**{"safe:x": first, "safe:y": lambda: done.append("y"),
                                        "init": lambda: done.append("init")})})
    ex.submit(req(1, "t", "safe:x"), 0.0)
    ex.submit(req(2, "t", "safe:y"), 0.0)
    ex.submit(req(3, "t", "init"), 0.0)
    gate.set()
    results = collect(ex, 3)
    assert all(r.ok for r in results) and done == ["x", "y", "init"]
    ex.shutdown()
