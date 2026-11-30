"""Executive parameter validation.

Purpose:  Report which executive params are missing or out of range, and
          fingerprint them. Shared by BOOT (checked once at start) and FDIR
          (checked continuously, so SAFE stays active while a bad param remains).
Inputs:   ``ExecutiveParams``.
Outputs:  ``validate_params`` -> problem strings; empty means usable.
          ``params_checksum`` -> CRC32 of every field.

Range checks miss a plausible-but-wrong value (0.05 flipped to 0.5). The
checksum catches any change at all. BOOT records it at start; FDIR recomputes
it each tick, and a difference means the in-memory params changed after boot.
Status:   [NEW]
Port from: none

There are no fallback values here. Defaults belong in ``ExecutiveParams``
itself, so there is one place that says what a value is.

``REQUIRED`` lists the params some *implemented* code reads. A mode adds its
fields when it is implemented. Fields still waiting on an open question stay
out, or every boot would fail on them.
"""
from __future__ import annotations

import json
import zlib
from dataclasses import asdict
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams

REQUIRED = (
    "heartbeat_period_s",
    "boot_loop_resets",
    "boot_loop_window_s",
    "boot_health_wait_s",
    "safe_min_dwell_s",
    "safe_clear_hold_s",
    "handler_fault_reset_ticks",
    "handler_fault_log_size",
    "max_degraded_s",
    "common_cause_count",
    "common_cause_window_s",
    "health_read_timeout_s",
    "health_stale_after_s",
    "safe_retry_s",
    "startup_safe_timeout_s",
    "startup_safe_attempts",
    "safe_hold_max_rate",
)

# Scalar params that must be positive whenever they are set.
POSITIVE_IF_SET = (
    "detumble_rate_threshold",
    "detumble_hold_s",
    "pointing_error_tolerance",
    "rate_tolerance",
    "deploy_inhibit_s",
    "deploy_max_burn_s",
    "deploy_max_attempts",
    "control_period_s",
    "safe_slew_rate",
    "safe_gain_scale",
    "safe_wheel_momentum_limit",
)


def is_positive_number(value: object) -> bool:
    """True for a real, positive int or float.

    Code that runs while params may be bad (FDIR, SAFE, the reset check) calls
    this before reading a value, so a corrupt param degrades a check instead of
    raising. NaN fails ``> 0``, and bool is excluded because it is an int
    subclass. Infinity passes; use ``math.isfinite`` where that matters.
    """
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value > 0


# Fields with no check yet, and why. A test requires every ``ExecutiveParams``
# field to appear in exactly one of ``REQUIRED``, ``POSITIVE_IF_SET`` or here,
# so adding a field without deciding how to check it fails.
UNCHECKED = {
    "fdir_limits": "checked field by field in _fdir_limit_problems",
    "watchdog": "checked field by field in watchdog_problems",
    "bus_voltage_key": "checked in watchdog_problems",
    "bus_current_key": "checked in watchdog_problems",
    "subsystems": "checked field by field in containment_problems",
    "blackout_allowance_s": "checked field by field in containment_problems",
    "capability_requirements": "checked field by field in containment_problems",
}


def validate_params(params: ExecutiveParams) -> list[str]:
    """Return a description of every problem found; empty if none."""
    problems = []
    for name in REQUIRED:
        value = getattr(params, name, None)
        if value is None:
            problems.append(f"{name} is missing")
        elif not is_positive_number(value):
            problems.append(f"{name}={value!r} must be a positive number")
    for name in POSITIVE_IF_SET:
        value = getattr(params, name, None)
        if value is not None and not is_positive_number(value):
            problems.append(f"{name}={value!r} must be a positive number")
    problems += _fdir_limit_problems(params)
    problems += containment_problems(params)
    problems += watchdog_problems(params)
    return problems


def _is_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _non_negative(value: object) -> bool:
    """A real number >= 0; infinity allowed (it means "unlimited")."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value >= 0


# Estimate flags a requirement may name alongside channels.
CONDITIONS = ("orbit_valid",)


def parse_requirement(item: str) -> tuple[str, Optional[int]]:
    """``"wheels>=3"`` -> ``("wheels", 3)``; ``"vn100.gyro"`` -> itself, None.
    A count that isn't a number comes back as 0, which validation rejects."""
    name, sep, count = item.partition(">=")
    if not sep:
        return item, None
    return name, int(count) if count.isdigit() else 0


def containment_problems(params: ExecutiveParams) -> list[str]:
    """Problems in the fault-containment params. Safe on any garbage."""
    from cloversat.config.executive_params import RecoveryRung, SubsystemFdirParams
    from cloversat.datatypes.command_types import Mode, SubMode

    problems: list[str] = []
    subsystems = getattr(params, "subsystems", None)
    if not isinstance(subsystems, dict) or not subsystems:
        return ["subsystems must be a non-empty dict"]
    qualified: set[str] = set()
    for name, sub in subsystems.items():
        where = f"subsystems[{name!r}]"
        if not isinstance(name, str) or not name or "." in name:
            problems.append(f"{where}: name must be a non-empty string without '.'")
        if not isinstance(sub, SubsystemFdirParams):
            problems.append(f"{where} must be SubsystemFdirParams")
            continue
        channels = sub.channels
        if not (isinstance(channels, list) and channels and all(isinstance(c, str) and c and "." not in c for c in channels)):
            problems.append(f"{where}.channels must be a non-empty list of names without '.'")
        elif len(set(channels)) != len(channels):
            problems.append(f"{where}.channels has duplicates")
        else:
            qualified.update(f"{name}.{c}" for c in channels)
        ladder = sub.ladder
        if not (isinstance(ladder, list) and ladder and all(isinstance(r, RecoveryRung) for r in ladder)):
            problems.append(f"{where}.ladder must be a non-empty list of RecoveryRung")
        else:
            if len({r.name for r in ladder}) != len(ladder) or not all(isinstance(r.name, str) and r.name for r in ladder):
                problems.append(f"{where}.ladder needs unique, non-empty rung names")
            for r in ladder:
                if not _non_negative(r.blackout_s) or r.blackout_s != r.blackout_s:
                    problems.append(f"{where}.ladder {r.name!r}: blackout_s must be a number >= 0")
                if not is_positive_number(r.timeout_s):
                    problems.append(f"{where}.ladder {r.name!r}: timeout_s must be a positive number")
        for f in ("stale_after_s", "settle_s", "retry_s", "flap_window_s"):
            if not is_positive_number(getattr(sub, f)):
                problems.append(f"{where}.{f} must be a positive number")
        for f, low in (("detect_ticks", 1), ("verify_good_samples", 1), ("flap_limit", 1), ("frozen_samples", 2)):
            v = getattr(sub, f)
            if not (_is_int(v) and v >= low):
                problems.append(f"{where}.{f} must be an int >= {low}")
        if not isinstance(sub.actuator, bool):
            problems.append(f"{where}.actuator must be a bool")

    valid_modes = {m.name for m in Mode}
    valid_keys = valid_modes | {f"{m}:{s.name}" for m in ("OPERATIONAL",) for s in SubMode}
    allowance = getattr(params, "blackout_allowance_s", None)
    if not isinstance(allowance, dict):
        problems.append("blackout_allowance_s must be a dict")
    else:
        for key, table in allowance.items():
            if key not in valid_keys:
                problems.append(f"blackout_allowance_s: unknown mode key {key!r}")
            if not isinstance(table, dict):
                problems.append(f"blackout_allowance_s[{key!r}] must be a dict")
                continue
            for ch, seconds in table.items():
                if ch != "*" and ch not in qualified:
                    problems.append(f"blackout_allowance_s[{key!r}]: unknown channel {ch!r}")
                if not _non_negative(seconds) or seconds != seconds:
                    problems.append(f"blackout_allowance_s[{key!r}][{ch!r}] must be a number >= 0")

    requirements = getattr(params, "capability_requirements", None)
    if not isinstance(requirements, dict):
        problems.append("capability_requirements must be a dict")
    else:
        # BOOT, SAFE and plain OPERATIONAL are judged by other keys, so an
        # entry for them would be silently ignored.
        keys = {"DETUMBLE", "ORIENT_TRANSITION", "SAFE_SUN_SEEK"} | {f"OPERATIONAL:{s.name}" for s in SubMode}
        for key, alternatives in requirements.items():
            where = f"capability_requirements[{key!r}]"
            if key not in keys:
                problems.append(f"capability_requirements: unknown key {key!r}")
            if not (isinstance(alternatives, dict) and alternatives
                    and all(isinstance(n, str) and n for n in alternatives)
                    and all(isinstance(a, list) and a and all(isinstance(c, str) for c in a)
                            for a in alternatives.values())):
                problems.append(f"{where} must map names to non-empty lists of items")
                continue
            for item in (i for alt in alternatives.values() for i in alt):
                name, count = parse_requirement(item)
                if count is not None:
                    if not 1 <= count <= sum(q.startswith(f"{name}.") for q in qualified):
                        problems.append(f"{where}: bad count {item!r}")
                elif name not in qualified and name not in CONDITIONS:
                    problems.append(f"{where}: unknown item {item!r}")
    return problems


def watchdog_problems(params: ExecutiveParams) -> list[str]:
    """Problems in the task supervision and health params. Safe on any garbage."""
    from cloversat.config.executive_params import WatchdogTaskParams

    problems = [
        f"{name} must be a non-empty string"
        for name in ("bus_voltage_key", "bus_current_key")
        if not (isinstance(getattr(params, name, None), str) and getattr(params, name))
    ]
    tasks = getattr(params, "watchdog", None)
    if not isinstance(tasks, dict) or "control" not in tasks:
        # Without the control loop supervised, a hung loop would never reset.
        return problems + ["watchdog must be a dict that supervises 'control'"]
    for name, task in tasks.items():
        where = f"watchdog[{name!r}]"
        if not isinstance(name, str) or not name:
            problems.append(f"{where}: name must be a non-empty string")
        if not isinstance(task, WatchdogTaskParams):
            problems.append(f"{where} must be WatchdogTaskParams")
            continue
        deadline, stall = task.deadline_s, task.stall_after_s
        if not (is_positive_number(deadline) and is_positive_number(stall) and stall > deadline):
            problems.append(f"{where}: need 0 < deadline_s < stall_after_s")
        if not isinstance(task.critical, bool):
            problems.append(f"{where}.critical must be a bool")
    control = tasks.get("control")
    if isinstance(control, WatchdogTaskParams) and control.critical is not True:
        problems.append("watchdog['control'] must be critical")
    return problems


def _fdir_limit_problems(params: ExecutiveParams) -> list[str]:
    limits = params.fdir_limits
    problems = []
    for name in ("low_power_enter_v", "low_power_exit_v"):
        value = getattr(limits, name, None)
        if not is_positive_number(value):
            problems.append(f"fdir_limits.{name}={value!r} must be a positive number")
    enter, exit_ = getattr(limits, "low_power_enter_v", None), getattr(limits, "low_power_exit_v", None)
    if is_positive_number(enter) and is_positive_number(exit_) and exit_ <= enter:
        # Equal or inverted thresholds remove the hysteresis band.
        problems.append("fdir_limits.low_power_exit_v must be above low_power_enter_v")
    return problems


def params_checksum(params: ExecutiveParams) -> int:
    """CRC32 over every field, nested watchdog settings included.

    Sorted-key JSON makes it independent of dict order, and NaN and infinity
    still serialize, so a corrupted float can't make the check itself fail.
    """
    blob = json.dumps(asdict(params), sort_keys=True, default=repr).encode()
    return zlib.crc32(blob)
