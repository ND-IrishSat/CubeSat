"""Software watchdog supervisor.

Purpose:  Know whether the software tasks are still running, and kick the
          hardware watchdog only when it is right to keep the computer up.
Inputs:   ``check_in(task, t)`` calls, ``ExecutiveParams.watchdog``,
          ``WatchdogInterface``, a reset request.
Outputs:  ``TaskHealth`` per task; hardware kicks.
Status:   [NEW]
Port from: none

This supervises *tasks* only. Devices are judged from their data by
``fault_containment.py``, which recovers them without resetting the computer.

The reset itself is done by hardware: the Pi's watchdog timer resets the board
when nobody kicks it in time. Software's only move is to stop kicking, which it
does when
    - a critical task is STALLED, or
    - the caller asks for a reset (``FdirFlags.reset_requested`` for corrupted
      params, or ``executive_reset_required`` for a SAFE that keeps failing).
Nothing latches: if the cause goes away before the timer expires, kicking
resumes. Likewise if the task that calls ``kick_if_healthy`` (the heartbeat)
hangs, the kicks stop by themselves.

Task health is a function of the time since the last check-in, so there is no
stored state to get stuck. A task that has never checked in is timed from the
first time the supervisor looked at it.

Time to reset after a critical hang is ``stall_after_s`` + up to one heartbeat
period + the hardware timeout.

Not handled: restarting a stalled non-critical task. It is only reported.
"""
from __future__ import annotations

import copy
from typing import TYPE_CHECKING

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.health_types import TaskHealth
from cloversat.executive.param_checks import watchdog_problems

if TYPE_CHECKING:
    from cloversat.devices.interfaces.watchdog_interface import WatchdogInterface


class WatchdogSupervisor:
    """Task deadline tracking in front of the hardware watchdog.

    ``check_in`` may be called from any task's thread: it only stores a float.
    """

    def __init__(self, params: ExecutiveParams, watchdog: WatchdogInterface) -> None:
        # A private copy, so later corruption of the live params can't change
        # who gets supervised (FDIR's checksum reports that separately). With
        # an unusable table, supervise from the class defaults: refusing to
        # kick on a bad config would reset forever.
        source = params if not watchdog_problems(params) else ExecutiveParams()
        self._tasks = copy.deepcopy(source.watchdog)
        self._watchdog = watchdog
        self._last: dict[str, float] = {}
        self.unknown_check_ins: set[str] = set()
        self.kick_failures = 0

    def check_in(self, task: str, t: float) -> None:
        """Record that ``task`` ran at time ``t``. An unlisted name is not
        supervised; it is remembered in ``unknown_check_ins``."""
        if task in self._tasks:
            self._last[task] = t
        else:
            self.unknown_check_ins.add(task)

    def update(self, t: float) -> dict[str, TaskHealth]:
        """``TaskHealth`` of every supervised task at time ``t``."""
        health = {}
        for name, limits in self._tasks.items():
            age = t - self._last.setdefault(name, t)
            if age > limits.stall_after_s:
                health[name] = TaskHealth.STALLED
            elif age > limits.deadline_s:
                health[name] = TaskHealth.LATE
            else:
                health[name] = TaskHealth.ON_TIME
        return health

    def kick_if_healthy(self, t: float, reset_requested: bool = False) -> bool:
        """Kick the hardware watchdog unless a reset is wanted; True if kicked."""
        if reset_requested:
            return False
        health = self.update(t)
        if any(h is TaskHealth.STALLED and self._tasks[n].critical for n, h in health.items()):
            return False
        try:
            self._watchdog.kick()
        except Exception:
            # Nothing to do but count it: if kicks keep failing the hardware
            # resets us, and a crash here would only bring that on sooner.
            self.kick_failures += 1
            return False
        return True
