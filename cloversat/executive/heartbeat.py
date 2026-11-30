"""Heartbeat.

Purpose:  Collect health once per second into a ``HealthReport``.
Inputs:   ``HealthInterface`` readings, watchdog supervisor task health.
Outputs:  ``HealthReport``.
Status:   [NEW]
Port from: none

``collect`` always returns a report and never blocks for long. This matters
because the same task kicks the hardware watchdog: if a hung sensor read could
stall it, a dead health sensor would reset the computer, again on every boot.
So reads run on a worker thread with ``health_read_timeout_s``. While one is
hung, no new read of any kind is started (they would queue behind it), and the
report says so.

A reading that fails, times out, is marked invalid, is stale or is the wrong
shape is left at its "unknown" value (NaN or empty) and named in
``HealthReport.errors``. It is never replaced with an old value: FDIR decides
what unknown means (a NaN bus voltage holds the power state).

The heartbeat task, driven by ``main.py``, each period:
    report = heartbeat.collect(t)
    flags = fdir.evaluate(report, ...)
    supervisor.kick_if_healthy(t, reset_requested=...)

Related open questions: HW (health sensors).
"""
from __future__ import annotations

import math
from concurrent.futures import Future, ThreadPoolExecutor, TimeoutError as FutureTimeout
from typing import TYPE_CHECKING, Any, Callable, Optional

from cloversat.config.executive_params import ExecutiveParams
from cloversat.datatypes.health_types import HealthReport
from cloversat.executive.param_checks import is_positive_number

if TYPE_CHECKING:
    from cloversat.devices.interfaces.health_interface import HealthInterface
    from cloversat.executive.watchdog_supervisor import WatchdogSupervisor


def _number(value: object) -> float:
    """``value`` as a finite float, else NaN."""
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
        return float(value)
    return float("nan")


class Heartbeat:
    """Builds a ``HealthReport`` at ``heartbeat_period_s``."""

    def __init__(self, params: ExecutiveParams, health: HealthInterface, supervisor: WatchdogSupervisor) -> None:
        defaults = ExecutiveParams()

        def usable(name: str, ok: Callable[[Any], bool]) -> Any:
            value = getattr(params, name, None)
            return value if ok(value) else getattr(defaults, name)

        # Copied out at construction; a bad value falls back to the class default.
        self._timeout = usable("health_read_timeout_s", is_positive_number)
        self._stale_after = usable("health_stale_after_s", is_positive_number)
        self._voltage_key = usable("bus_voltage_key", lambda v: isinstance(v, str) and v != "")
        self._current_key = usable("bus_current_key", lambda v: isinstance(v, str) and v != "")
        self._health = health
        self._supervisor = supervisor
        self._pool = ThreadPoolExecutor(max_workers=1)
        self._hung: Optional[Future] = None

    def collect(self, t: float) -> HealthReport:
        """Read health sensors and task health; return the report."""
        report = HealthReport(t=t, tasks=self._supervisor.update(t))
        power = self._read("power", self._health.read_power, t, report.errors)
        if power is not None:
            report.bus_voltage = _number(power.get(self._voltage_key))
            report.bus_current = _number(power.get(self._current_key))
        temps = self._read("temperatures", self._health.read_temps, t, report.errors)
        if temps is not None:
            report.temperatures = dict(temps)
        panels = self._read("panel_currents", self._health.read_panel_currents, t, report.errors)
        if panels is not None:
            report.panel_currents = dict(panels)
        return report

    def close(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)

    def _read(self, what: str, fn: Callable, t: float, errors: list[str]) -> Optional[dict]:
        """The sample's dict, or None with the reason appended to ``errors``."""

        def fail(why: str) -> None:
            errors.append(f"health:{what}: {why}")

        if self._hung is not None:
            if not self._hung.done():
                return fail("skipped, an earlier read is still hung")
            self._hung = None  # it came back; its result is old, so drop it
        future: Optional[Future] = None
        try:
            future = self._pool.submit(fn)  # can raise if no thread can start
            sample = future.result(timeout=self._timeout)
            if not sample.valid:
                return fail("invalid")
            # Slightly negative is normal: the sample is taken after ``t``
            # while the read runs. Written so a NaN timestamp also fails.
            if not -self._timeout <= t - sample.t <= self._stale_after:
                return fail("stale")
            if not isinstance(sample.value, dict):
                return fail("wrong shape")
            return sample.value
        except FutureTimeout:
            self._hung = future
            return fail("timed out")
        except Exception as exc:
            return fail(repr(exc))
