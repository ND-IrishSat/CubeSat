"""Startup actuator safing.

Purpose:  Put every actuator in its safe state before anything else runs.
Inputs:   Actuators (``init()`` and ``safe()``), ``ExecutiveParams``.
Outputs:  One ``ActionResult`` per actuator, for FDIR.
Status:   [NEW]
Port from: none

Why this is first: a reset of the flight computer does not reset the boards on
the other side of I2C. A PWM expander keeps driving its last command, so a
torquer, wheel or burn circuit can still be energized when we come back. Run
this right after the buses are up and before loading state or entering BOOT.

Each actuator gets ``init()`` and then ``safe()``, one at a time (they may share
a bus). ``safe()`` is tried even if ``init()`` raised, and decides the outcome.
A call that hangs is abandoned after ``startup_safe_timeout_s`` so one stuck
board can't stop the others being safed; it is not retried, since its thread
still holds whatever it was stuck on.

``main.py`` passes the results to the first ``FdirChecks.evaluate`` (as
``results=``, along with ``observations``). A failed one raises CRITICAL_FAULT
and containment keeps re-requesting ``safe`` until it succeeds, so each name
here must also be known to the ``RecoveryExecutor`` and offer a ``safe`` action.
Include the deployable: an energized burn circuit is the worst one to miss.

This runs before the hardware watchdog is being kicked: if the watchdog is
already armed, its timeout must exceed the worst case here,
``len(actuators) * startup_safe_attempts * startup_safe_timeout_s``.
"""
from __future__ import annotations

import threading
from typing import Mapping, Protocol

from cloversat.config.executive_params import ExecutiveParams
from cloversat.executive.fault_containment import SAFE_ACTION, ActionResult
from cloversat.executive.param_checks import is_positive_number

# Containment numbers its requests from 1, so 0 marks "no request asked for this".
STARTUP_REQUEST_ID = 0


class Actuator(Protocol):
    def init(self) -> None: ...

    def safe(self) -> None: ...


def safe_actuators(actuators: Mapping[str, Actuator], params: ExecutiveParams) -> list[ActionResult]:
    """Safe every actuator, in the order given. Never raises on a device fault."""
    defaults = ExecutiveParams()
    timeout = params.startup_safe_timeout_s
    if not is_positive_number(timeout) or timeout == float("inf"):
        timeout = defaults.startup_safe_timeout_s
    attempts = params.startup_safe_attempts
    if not (is_positive_number(attempts) and isinstance(attempts, int)):
        attempts = defaults.startup_safe_attempts
    results = []
    for name, device in actuators.items():
        for _ in range(attempts):
            ok, detail, hung = _try_once(device, timeout)
            if ok or hung:
                break
        results.append(ActionResult(STARTUP_REQUEST_ID, name, SAFE_ACTION, ok, detail))
    return results


def _try_once(device: Actuator, timeout: float) -> tuple[bool, str, bool]:
    """(safed, reason if not, hung)."""
    outcome: list[tuple[bool, str]] = []

    def work() -> None:
        init_error = ""
        try:
            device.init()
        except Exception as exc:
            init_error = f"init raised {exc!r}; "
        try:
            device.safe()
            outcome.append((True, init_error.rstrip("; ")))
        except Exception as exc:
            outcome.append((False, f"{init_error}safe raised {exc!r}"))

    # A daemon thread, so a call that never returns can't block shutdown.
    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    thread.join(timeout)
    if thread.is_alive() or not outcome:
        return False, "timeout", True
    return (*outcome[0], False)
