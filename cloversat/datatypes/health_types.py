"""Health and telemetry shapes.

Purpose:  Heartbeat output, telemetry records, and watchdog subsystem health.
Inputs:   n/a
Outputs:  ``HealthReport``, ``TelemetryRecord``, ``TaskHealth``.
Status:   [NEW]
Port from: none

Related open questions: OQ-9 (telemetry record format), HW (health sensors).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class TaskHealth(Enum):
    """Whether a software task is still checking in. Derived each time from how
    long ago it last did; nothing is stored, so it isn't a state machine.

    Device faults are not reported here: ``executive/fault_containment.py``
    judges devices from their data.
    """

    ON_TIME = "on_time"
    LATE = "late"
    STALLED = "stalled"


@dataclass
class HealthReport:
    """1 Hz snapshot built by ``executive/heartbeat.py``.

    Fields are placeholders until health sensors are chosen (HW).

    Attributes:
        t: Report time [s].
        bus_voltage: Main bus voltage [V].
        bus_current: Main bus current [A].
        temperatures: Named temperatures [K].
        panel_currents: Named solar panel currents [A].
        tasks: ``TaskHealth`` per supervised software task.
        errors: Health readings that could not be taken this time, and why.
    """

    t: float
    bus_voltage: float = float("nan")
    bus_current: float = float("nan")
    temperatures: dict[str, float] = field(default_factory=dict)
    panel_currents: dict[str, float] = field(default_factory=dict)
    tasks: dict[str, TaskHealth] = field(default_factory=dict)
    errors: list[str] = field(default_factory=list)


@dataclass
class TelemetryRecord:
    """One telemetry item queued for comms. Format blocked on OQ-9.

    Attributes:
        t: Record time [s].
        kind: Record type tag (e.g. "health", "adcs", "event").
        payload: Record contents.
    """

    t: float
    kind: str
    payload: dict[str, Any]
