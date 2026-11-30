"""Fault detection, isolation, and recovery checks.

Purpose:  Check the ``HealthReport`` and ``StateEstimate`` against limits and
          report which SAFE reasons are active. FDIR only reports; the state
          manager acts on ``FdirFlags``.
Inputs:   ``HealthReport``, ``StateEstimate``, the current ``Mode``,
          ``ExecutiveParams.fdir_limits``.
Outputs:  ``FdirFlags`` (read by the state manager and SAFE).
Status:   [NEW]  Phase 1: the checks below. Sensor freshness and rate-spike
          checks are not built.
Port from: none

``evaluate`` is a plain function of its inputs plus the small amount of state
below, so it is tested with fake reports and needs no threads or timers.

Checks, and the reason each raises (``SafeReason``):
    Low power       ``PowerState`` machine with hysteresis -> LOW_POWER.
    Estimator       ``attitude_valid`` and ``rates_valid`` -> ESTIMATOR_INVALID,
                    checked only in OPERATIONAL (except MOMENTUM_DUMP, where
                    it is only logged) and SAFE. In SAFE it is a fault
                    entry only, never a held reason: SAFE is passive and cannot
                    repair the filter, so holding it would trap the spacecraft.
                    SAFE exits to DETUMBLE and ORIENT_TRANSITION reacquires.
    Tasks           From the watchdog supervisor's ``TaskHealth``: LATE or
                    STALLED is a fault entry. A STALLED *critical* task also
                    raises CRITICAL_FAULT while the hardware watchdog (no longer
                    kicked) is on its way to resetting. Device faults are not
                    here; see containment below.
    Health reads    ``HealthReport.errors`` are passed through as fault entries.
    Boot loop       ``is_boot_loop`` on the reset history BOOT recorded ->
                    BOOT_LOOP. Re-evaluated every tick; clears by itself as the
                    window slides.
    Params          ``validate_params`` problems, or a checksum that differs
                    from BOOT's baseline -> PARAMS_INVALID. A checksum change
                    also sets ``reset_requested``.

``evaluate`` runs while params may be corrupt, so it never raises on a bad
param: a check whose inputs are unusable is skipped and recorded as a fault.

Per-device fault containment (``fault_containment.py``) is optional input:
``evaluate`` only runs it when ``observations`` is given. It turns channel
readings into isolate/recover actions and four conditions, mapped to reasons:
    the mode's capability is lost            -> SUBSYSTEM_RECOVERY
    a needed channel isolated too long       -> SUBSYSTEM_RECOVERY
    several devices down together            -> CRITICAL_FAULT
    an actuator not confirmed safed          -> CRITICAL_FAULT
A single lost channel that the mode can live without raises nothing.
In SAFE, SUBSYSTEM_RECOVERY is also held while OPERATIONAL is impossible and the
rates are known to be below ``safe_hold_max_rate``.

``set_boot_context`` must be called once after BOOT's RECORD_RESET step. Until
then the boot-loop and checksum checks are skipped.

Related open questions: OQ-4 (limits), OQ-7 (SAFE).

Later:
    - South Atlantic Anomaly pass logging.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, Mapping, Optional, Sequence

from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.datatypes.health_types import TaskHealth
from cloversat.executive.boot_mode import is_boot_loop
from cloversat.executive.fault_containment import ActionRequest, ActionResult, FaultContainment, Reading
from cloversat.executive.param_checks import (
    CONDITIONS,
    is_positive_number,
    params_checksum,
    validate_params,
)

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams
    from cloversat.datatypes.health_types import HealthReport
    from cloversat.datatypes.state_types import PersistedState, StateEstimate

# Modes in which the estimator is expected to be valid. DETUMBLE has to run
# without attitude and ORIENT_TRANSITION is where attitude is acquired.
ESTIMATOR_CHECKED_MODES = frozenset({Mode.OPERATIONAL, Mode.SAFE})


class SafeReason(Enum):
    """Why FDIR wants SAFE. SAFE stays active until every reason has cleared."""

    LOW_POWER = "low_power"
    BOOT_LOOP = "boot_loop"
    SUBSYSTEM_RECOVERY = "subsystem_recovery"  # a subsystem is being restarted
    CRITICAL_FAULT = "critical_fault"
    ESTIMATOR_INVALID = "estimator_invalid"
    PARAMS_INVALID = "params_invalid"


@dataclass
class FdirFlags:
    """FDIR output for this tick.

    Attributes:
        valid: False until FDIR has evaluated its first ``HealthReport``.
            "No reasons" means nothing while this is False, so BOOT waits for
            it and SAFE will not treat an invalid tick as cleared.
        force_safe: State manager must enter SAFE. True whenever
            ``safe_reasons`` is non-empty.
        safe_reasons: Active reasons for SAFE. SAFE reads these to know what
            has to clear before it can exit.
        low_power: Battery is below the entry threshold. Hysteresis (separate
            enter and exit thresholds) is applied upstream, never in a mode.
        faults: Names of active faults.
        disabled_subsystems: Subsystems FDIR has disabled.
        actions: Recovery actions for an executor to perform this tick (see
            ``fault_containment``). FDIR asks; it never touches a device.
        available_submodes: Usable OPERATIONAL sub-mode -> the requirement
            alternative it would run on (e.g. ``{"SUN_POINT": "ephemeris"}``).
            The handler picks only from these. None if containment didn't run.
        sun_seek_capable: Enough healthy hardware for SAFE to sun-seek.
        channel_states: ``ChannelState`` name per qualified channel.
        device_states: ``DeviceState`` name per device.
        reset_requested: The in-memory params no longer match the checksum
            taken at boot, which only memory corruption explains, and a reset
            reloads them. ``main.py`` stops kicking the hardware watchdog. Not
            set for params that were already invalid at boot: a reset would
            reproduce them.
    """

    valid: bool = False
    force_safe: bool = False
    safe_reasons: set[SafeReason] = field(default_factory=set)
    low_power: bool = False
    faults: list[str] = field(default_factory=list)
    disabled_subsystems: list[str] = field(default_factory=list)
    reset_requested: bool = False
    available_submodes: Optional[dict[str, str]] = None
    sun_seek_capable: bool = True
    actions: list[ActionRequest] = field(default_factory=list)
    channel_states: dict[str, str] = field(default_factory=dict)
    device_states: dict[str, str] = field(default_factory=dict)


class PowerState(Enum):
    """Low-power hysteresis. NORMAL until the voltage falls below the entry
    threshold, then LOW until it rises above the (higher) exit threshold. In
    between, the state holds, so a voltage hovering near one level can't flip
    ``low_power`` every tick."""

    NORMAL = "normal"
    LOW = "low"


POWER_STATE_TRANSITIONS: dict[PowerState, frozenset[PowerState]] = {
    PowerState.NORMAL: frozenset({PowerState.LOW}),
    PowerState.LOW: frozenset({PowerState.NORMAL}),
}


class FdirChecks:
    """Evaluates fault checks each tick."""

    def __init__(self, params: ExecutiveParams) -> None:
        self._params = params
        self._power = PowerState.NORMAL
        self._reset_state: Optional[PersistedState] = None
        self._baseline_checksum: Optional[int] = None
        self._wall_offset: Optional[float] = None
        self._containment = FaultContainment.from_params(params)

    @property
    def power_state(self) -> PowerState:
        return self._power

    def set_boot_context(
        self,
        state: PersistedState,
        baseline_checksum: int,
        wall_offset: Optional[float],
    ) -> None:
        """Hand over what BOOT learned: ``state`` (with this boot recorded in
        ``recent_reset_times``), the params checksum taken at boot, and
        ``wall_offset`` = RTC time minus the ``t`` passed to ``evaluate``, so
        ``t`` can be compared with the RTC-stamped resets. ``None`` means the
        RTC could not be restored, so boot-loop detection is skipped."""
        self._reset_state = state
        self._baseline_checksum = baseline_checksum
        self._wall_offset = wall_offset

    def evaluate(
        self,
        health: HealthReport,
        estimate: StateEstimate,
        t: float,
        mode: Mode,
        submode: Optional[SubMode] = None,
        observations: Optional[Mapping[str, Reading]] = None,
        results: Sequence[ActionResult] = (),
    ) -> FdirFlags:
        """Run all checks and return this tick's flags.

        ``mode`` and ``submode`` are what was active this tick (the state
        manager's ``mode`` before stepping); the estimator check and the
        blackout allowances depend on them. ``observations`` maps qualified
        channel names (``vn100.gyro``) to readings, and ``results`` carries the
        outcomes of actions requested on earlier ticks. ``observations=None``
        means containment is not wired in yet, and it is skipped.
        """
        reasons: set[SafeReason] = set()
        faults: list[str] = []
        self._check_power(health, reasons, faults)
        self._check_estimator(estimate, mode, submode, reasons, faults)
        self._check_tasks(health, reasons, faults)
        faults.extend(health.errors)
        flags_extra = self._check_containment(estimate, mode, submode, observations, results, t, reasons, faults)
        if flags_extra["operational_lost"] and mode is Mode.SAFE and self._rates_low(estimate):
            # Leaving would only lead back here through DETUMBLE.
            reasons.add(SafeReason.SUBSYSTEM_RECOVERY)
            faults.append("safe_held: operational impossible")
        problems = validate_params(self._params)
        params_changed = self._check_params(problems, reasons, faults)
        self._check_boot_loop(problems, t, reasons)
        return FdirFlags(
            valid=True,
            force_safe=bool(reasons),
            safe_reasons=reasons,
            low_power=self._power is PowerState.LOW,
            faults=sorted(faults),
            disabled_subsystems=flags_extra["disabled"],
            reset_requested=params_changed,
            actions=flags_extra["actions"],
            available_submodes=flags_extra["submodes"],
            sun_seek_capable=flags_extra["sun_seek_capable"],
            channel_states=flags_extra["channels"],
            device_states=flags_extra["devices"],
        )

    def _goto_power(self, nxt: PowerState) -> None:
        if nxt not in POWER_STATE_TRANSITIONS[self._power]:
            raise RuntimeError(f"power state {self._power.name} -> {nxt.name} is not allowed")
        self._power = nxt

    def _check_power(self, health: HealthReport, reasons: set[SafeReason], faults: list[str]) -> None:
        v = health.bus_voltage
        if not (isinstance(v, (int, float)) and math.isfinite(v)):
            # A dead voltage sensor is not a dead battery: record it and hold
            # the current state rather than guess.
            faults.append("bus_voltage_invalid")
        else:
            limits = self._params.fdir_limits
            enter = getattr(limits, "low_power_enter_v", None)
            exit_ = getattr(limits, "low_power_exit_v", None)
            if not (is_positive_number(enter) and is_positive_number(exit_)):
                # Can't judge: hold the state. PARAMS_INVALID is raised separately.
                faults.append("low_power_limits_invalid")
            elif self._power is PowerState.NORMAL and v < enter:
                self._goto_power(PowerState.LOW)
            elif self._power is PowerState.LOW and v > exit_:
                self._goto_power(PowerState.NORMAL)
        if self._power is PowerState.LOW:
            reasons.add(SafeReason.LOW_POWER)

    def _check_estimator(
        self,
        estimate: StateEstimate,
        mode: Mode,
        submode: Optional[SubMode],
        reasons: set[SafeReason],
        faults: list[str],
    ) -> None:
        if mode not in ESTIMATOR_CHECKED_MODES:
            return
        if estimate.attitude_valid and estimate.rates_valid:
            return
        faults.append("estimator_invalid")
        # A momentum dump doesn't need attitude: it finishes, and pointing is
        # restored afterward (where this check applies again).
        if mode is Mode.OPERATIONAL and submode is not SubMode.MOMENTUM_DUMP:
            reasons.add(SafeReason.ESTIMATOR_INVALID)

    def _rates_low(self, estimate: StateEstimate) -> bool:
        """True only if the rates are *known* to be low. Unknown rates let SAFE
        exit to DETUMBLE, which stays there until it can confirm them."""
        limit = self._params.safe_hold_max_rate
        omega = getattr(estimate, "omega_body", None)
        if not (estimate.rates_valid and omega is not None and is_positive_number(limit)):
            return False
        return math.sqrt(sum(float(w) ** 2 for w in omega)) < limit

    def _check_containment(
        self,
        estimate: StateEstimate,
        mode: Mode,
        submode: Optional[SubMode],
        observations: Optional[Mapping[str, Reading]],
        results: Sequence[ActionResult],
        t: float,
        reasons: set[SafeReason],
        faults: list[str],
    ) -> dict:
        empty: dict = {"actions": [], "channels": {}, "devices": {}, "disabled": [], "submodes": None,
                       "operational_lost": False, "sun_seek_capable": True}
        if observations is None:
            return empty
        if self._containment is None:
            faults.append("containment_unavailable")
            return empty
        conditions = {name for name in CONDITIONS if getattr(estimate, name, False)}
        out = self._containment.update(observations, results, mode, submode, t, conditions)
        if out.capability_lost or out.degraded_too_long:
            reasons.add(SafeReason.SUBSYSTEM_RECOVERY)
        if out.common_cause or out.isolation_unconfirmed:
            reasons.add(SafeReason.CRITICAL_FAULT)
        faults.extend(out.faults)
        if out.capability_lost:
            faults.append("capability_lost")
        if out.common_cause:
            faults.append("common_cause")
        if out.isolation_unconfirmed:
            faults.append("isolation_unconfirmed")
        faults.extend(f"unavailable:{s.name}" for s in SubMode if s.name not in out.available_submodes)
        return {
            "actions": out.actions,
            "channels": {q: c.name for q, c in out.channel_states.items()},
            "devices": {n: d.name for n, d in out.device_states.items()},
            "disabled": out.disabled,
            "submodes": out.available_submodes,
            "operational_lost": out.operational_lost,
            "sun_seek_capable": out.sun_seek_capable,
        }

    def _check_tasks(self, health: HealthReport, reasons: set[SafeReason], faults: list[str]) -> None:
        for name, status in sorted(health.tasks.items()):
            if status is TaskHealth.ON_TIME:
                continue
            faults.append(f"{status.value}:{name}")
            if status is TaskHealth.STALLED and self._is_critical(name):
                reasons.add(SafeReason.CRITICAL_FAULT)

    def _is_critical(self, name: str) -> bool:
        # A task with no usable entry is treated as critical: if we don't know
        # what it does, we can't carry on without it.
        watchdog = self._params.watchdog
        entry = watchdog.get(name) if isinstance(watchdog, dict) else None
        return getattr(entry, "critical", True) is not False

    def _check_params(self, problems: list[str], reasons: set[SafeReason], faults: list[str]) -> bool:
        """Raise PARAMS_INVALID; return True if the params changed since boot."""
        faults.extend(f"params: {p}" for p in problems)
        changed = self._baseline_checksum is not None and params_checksum(self._params) != self._baseline_checksum
        if changed:
            faults.append("params_changed")
        if problems or changed:
            reasons.add(SafeReason.PARAMS_INVALID)
        return changed

    def _check_boot_loop(self, problems: list[str], t: float, reasons: set[SafeReason]) -> None:
        # With bad params the boot-loop inputs can't be trusted, and
        # PARAMS_INVALID already forces SAFE.
        if problems or self._reset_state is None or self._wall_offset is None:
            return
        if is_boot_loop(self._reset_state, t + self._wall_offset, self._params):
            reasons.add(SafeReason.BOOT_LOOP)
