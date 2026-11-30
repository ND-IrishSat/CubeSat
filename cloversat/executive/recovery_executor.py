"""Recovery executor.

Purpose:  Run the actions FDIR requests (``safe``, ``resync``, ``init``,
          ``reset``, ``power_cycle``) on the devices, off the control loop,
          with a timeout, and report each outcome.
Inputs:   ``ActionRequest`` from ``FdirFlags.actions``; the devices'
          ``recovery_actions()``.
Outputs:  ``ActionResult``, fed back to ``FdirChecks.evaluate(results=...)``.
Status:   [NEW]
Port from: none

A ``safe`` request is never refused as busy; it queues for the device's thread.

``submit`` returns at once and ``poll`` collects what finished. Each device has
its own single worker thread, so actions on one device never overlap and a
driver call that hangs (a serial port that never answers) blocks only that
device, never the 1 Hz loop. A hung call can't be killed: its device stays busy
and later requests for it fail immediately as ``busy`` until it returns. The
ladder then moves on, and ``DISABLED`` follows if nothing else works.

``power_cycle`` has its own lane. It doesn't go through the driver that may be
wedged (it toggles a rail), so it is the one action that can still run while a
driver call is hung.

Failure is always a result, never an exception: an unsupported action, a busy
device, a timeout, or an action that raises.
"""
from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from typing import Mapping

from cloversat.devices.interfaces.recovery_interface import RecoverableDevice
from cloversat.executive.fault_containment import ActionRequest, ActionResult, is_safe_action


@dataclass
class _InFlight:
    request: ActionRequest
    future: Future
    started: float
    reported: bool = False  # a timeout result was already sent


class RecoveryExecutor:
    def __init__(self, devices: Mapping[str, RecoverableDevice]) -> None:
        self._devices = dict(devices)
        self._pools: dict[tuple[str, bool], ThreadPoolExecutor] = {}
        self._running: dict[int, _InFlight] = {}
        self._done: list[ActionResult] = []

    def submit(self, request: ActionRequest, t: float) -> None:
        device = self._devices.get(request.subsystem)
        if device is None:
            self._fail(request, "unknown device")
            return
        try:
            fn = device.recovery_actions().get(request.action)
        except Exception as exc:
            self._fail(request, f"recovery_actions raised {exc!r}")
            return
        if fn is None:
            self._fail(request, "unsupported")
            return
        lane = self._lane(request)
        if self._lane_busy(lane) and not is_safe_action(request.action):
            self._fail(request, "busy")
            return
        pool = self._pools.setdefault(lane, ThreadPoolExecutor(max_workers=1))
        self._running[request.id] = _InFlight(request, pool.submit(fn), t)

    def poll(self, t: float) -> list[ActionResult]:
        """Results that became available since the last call."""
        for rid, job in list(self._running.items()):
            req = job.request
            if job.future.done():
                del self._running[rid]
                if job.reported:
                    continue  # the timeout was already reported; this is the late return
                try:
                    ok = job.future.result() is not False
                    detail = "" if ok else "returned False"
                except Exception as exc:
                    ok, detail = False, repr(exc)
                self._done.append(ActionResult(rid, req.subsystem, req.action, ok, detail))
            elif not job.reported and t - job.started > req.timeout_s:
                # Reported failed now, but the worker is still stuck in it, so
                # the device stays busy until the call returns.
                job.reported = True
                self._done.append(ActionResult(rid, req.subsystem, req.action, False, "timeout"))
        out, self._done = self._done, []
        return out

    def busy(self, subsystem: str) -> bool:
        """True while a driver call (not a power cycle) is still running."""
        return self._lane_busy((subsystem, False))

    @staticmethod
    def _lane(request: ActionRequest) -> tuple[str, bool]:
        return (request.subsystem, request.action == "power_cycle")

    def _lane_busy(self, lane: tuple[str, bool]) -> bool:
        """Safing calls don't count: they are short, several axes can be lost at
        once, and a rung may queue behind them."""
        return any(
            self._lane(j.request) == lane and not is_safe_action(j.request.action)
            for j in self._running.values()
        )

    def shutdown(self) -> None:
        for pool in self._pools.values():
            pool.shutdown(wait=False, cancel_futures=True)

    def _fail(self, request: ActionRequest, detail: str) -> None:
        self._done.append(ActionResult(request.id, request.subsystem, request.action, False, detail))
