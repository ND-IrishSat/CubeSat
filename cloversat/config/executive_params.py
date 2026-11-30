"""Executive parameters.

Purpose:  Mode exit criteria, FDIR limits, per-subsystem watchdog settings,
          deployment inhibit/burn limits, boot-loop thresholds.
Inputs:   n/a
Outputs:  ``ExecutiveParams``, ``WatchdogTaskParams``.
Status:   [NEW]
Port from: legacy/params.py (``DETUMBLE_THRESHOLD``, ``QUAT_ERROR_TOLERANCE``,
           ``ANGULAR_RATE_TOLERANCE``)

Related open questions: OQ-4 (thresholds), OQ-7 (SAFE exit).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

INF = float("inf")
# Three wheels on the body axes plus one skewed to share all three.
WHEEL_CHANNELS = ("roll", "pitch", "yaw", "skew")


@dataclass
class WatchdogTaskParams:
    """Supervision of one software task.

    Attributes:
        deadline_s: Longest normal gap between check-ins; past it the task is
            LATE [s].
        stall_after_s: Past this gap the task is STALLED [s].
        critical: If True, a STALLED task stops the hardware watchdog kicks, so
            the computer resets.
    """

    deadline_s: float = 1.0
    stall_after_s: float = 5.0
    critical: bool = False


def _default_watchdog() -> dict[str, WatchdogTaskParams]:
    """Placeholders. The heartbeat is not listed: it is the task that kicks, so
    if it stops, the kicks stop and the hardware watchdog covers it."""
    return {
        "control": WatchdogTaskParams(deadline_s=0.5, stall_after_s=3.0, critical=True),
        "telemetry": WatchdogTaskParams(deadline_s=10.0, stall_after_s=60.0),
        "slow_io": WatchdogTaskParams(deadline_s=5.0, stall_after_s=30.0),
    }


@dataclass
class RecoveryRung:
    """One step of a subsystem's recovery ladder, cheapest first.

    ``name`` is an action the subsystem's driver offers (``resync``, ``init``,
    ``reset``, ``power_cycle``), or ``observe`` to just wait.

    Attributes:
        name: Action name.
        blackout_s: How long the subsystem's channels are unavailable while the
            rung runs [s]. 0 for a rung that doesn't disturb them.
        timeout_s: The action is declared failed after this long [s]. For
            ``observe`` it is how long to wait.
    """

    name: str
    blackout_s: float = 0.0
    timeout_s: float = 5.0


@dataclass
class SubsystemFdirParams:
    """Fault containment for one device. Its channels are the sensors or axes
    FDIR judges separately; recovery acts on the whole device.

    Attributes:
        channels: Channel names. Qualified as ``<subsystem>.<channel>`` in
            the allowance and requirement tables.
        ladder: Recovery rungs, tried in order, cheapest first.
        actuator: True if the device must be told ``safe`` when isolated.
        stale_after_s: A channel with no fresh reading for this long is bad [s].
        detect_ticks: Bad ticks in a row before a channel is isolated.
        frozen_samples: Identical consecutive readings that count as frozen.
        verify_good_samples: Good readings in a row before an isolated channel
            counts as recovered.
        settle_s: After a rung finishes, how long the channels get to verify
            before the next rung is tried [s].
        retry_s: A disabled device is retried after this long [s].
        flap_limit: Isolations within ``flap_window_s`` that disable a device.
        flap_window_s: See ``flap_limit`` [s].
    """

    channels: list[str] = field(default_factory=list)
    ladder: list[RecoveryRung] = field(default_factory=list)
    actuator: bool = False
    stale_after_s: float = 3.0
    detect_ticks: int = 3
    frozen_samples: int = 20
    verify_good_samples: int = 5
    settle_s: float = 5.0
    retry_s: float = 1800.0
    flap_limit: int = 3
    flap_window_s: float = 1800.0


def _default_subsystems() -> dict[str, SubsystemFdirParams]:
    """Placeholders until the flight hardware is chosen (HW)."""
    return {
        "vn100": SubsystemFdirParams(
            channels=["gyro", "mag", "accel"],
            ladder=[
                RecoveryRung("observe", timeout_s=3.0),
                RecoveryRung("resync", blackout_s=0.1, timeout_s=2.0),
                RecoveryRung("init", blackout_s=3.0, timeout_s=10.0),
                RecoveryRung("reset", blackout_s=5.0, timeout_s=15.0),
            ],
        ),
        "wheels": SubsystemFdirParams(
            channels=list(WHEEL_CHANNELS),
            actuator=True,
            ladder=[RecoveryRung("observe", timeout_s=3.0), RecoveryRung("init", blackout_s=2.0, timeout_s=10.0)],
        ),
        # Backs up the gyro (with the mag). Unavailable in eclipse, which the
        # caller marks with ``Reading.unavailable``.
        "sun_sensor": SubsystemFdirParams(
            channels=["all"],
            ladder=[RecoveryRung("observe", timeout_s=3.0), RecoveryRung("init", blackout_s=1.0, timeout_s=5.0)],
        ),
        "torquers": SubsystemFdirParams(
            channels=["x", "y", "z"],
            actuator=True,
            ladder=[RecoveryRung("observe", timeout_s=3.0), RecoveryRung("init", blackout_s=1.0, timeout_s=5.0)],
        ),
    }


def _default_blackout_allowance() -> dict[str, dict[str, float]]:
    """Seconds each channel may be unavailable, by mode (``MODE`` or
    ``MODE:SUBMODE``). ``*`` covers any channel not listed; a missing channel
    or mode allows none. Placeholders.

    DETUMBLE allows nothing on the mag or gyro. The accelerometer is not used
    by any requirement and the sun sensor not by DETUMBLE, so neither blocks
    there. The wheels allow nothing outside BOOT and SAFE: recovery acts on the
    whole board, so it would stop the healthy wheels too."""
    free = {"vn100.accel": INF}
    torquers_free = {f"torquers.{axis}": INF for axis in "xyz"}
    wheels_never = {f"wheels.{name}": 0.0 for name in WHEEL_CHANNELS}
    return {
        "BOOT": {"*": INF},
        "SAFE": {"*": INF},
        "DETUMBLE": {"sun_sensor.all": INF, **free},
        "OPERATIONAL:SUN_POINT": {"*": 5.0, **wheels_never, **free},
        # GPS_POINT must stay long enough afterward to get a fix; the
        # OPERATIONAL handler is responsible for extending it.
        "OPERATIONAL:GPS_POINT": {"vn100.gyro": 3.0, "vn100.mag": 3.0, **torquers_free, **free},
        "OPERATIONAL:GROUND_POINT": {**torquers_free, **free},
        "OPERATIONAL:MOMENTUM_DUMP": {**free},
    }


def _default_capability_requirements() -> dict[str, dict[str, list[str]]]:
    """For each mode or ``OPERATIONAL:SUBMODE``, named alternatives that each
    suffice, most preferred first. One is intact if every item in it is met. An
    item is a channel (``vn100.gyro``), a count (``wheels>=3``: any three
    wheels) or an estimate condition (``orbit_valid``). ``SAFE_SUN_SEEK`` is not
    a mode: it is what SAFE needs to sun-seek.

    Losing ``OPERATIONAL:SUN_POINT``, the home sub-mode, forces SAFE. Losing
    another sub-mode only blocks it.

    SUN_POINT normally uses the sun sensor. Without it (eclipse, or a fault) the
    sun direction comes from time and orbit, and attitude from gyro + mag.
    MOMENTUM_DUMP needs the torquers, mag and wheels; holding attitude meanwhile
    is preferred but not required.

    An alternative belongs here only if something would catch it not working,
    which is why there is no wheel path for DETUMBLE until control can fly one.
    Placeholders."""
    dump = ["vn100.mag", "torquers>=3", "wheels>=3"]
    return {
        "DETUMBLE": {"torquers": ["vn100.mag", "torquers>=3"]},
        "ORIENT_TRANSITION": {
            "gyro": ["vn100.gyro", "vn100.mag"],
            "sun_sensor": ["vn100.mag", "sun_sensor.all"],
        },
        "OPERATIONAL:SUN_POINT": {
            "sensor_gyro": ["sun_sensor.all", "vn100.gyro", "wheels>=3"],
            "sensor_mag": ["sun_sensor.all", "vn100.mag", "wheels>=3"],
            "ephemeris": ["vn100.gyro", "vn100.mag", "orbit_valid", "wheels>=3"],
        },
        # No orbit condition: GPS_POINT is how the orbit gets fixed.
        "OPERATIONAL:GPS_POINT": {"gyro": ["vn100.gyro", "wheels>=3"]},
        "OPERATIONAL:GROUND_POINT": {"gyro": ["vn100.gyro", "orbit_valid", "wheels>=3"]},
        "OPERATIONAL:MOMENTUM_DUMP": {
            "hold_gyro": ["vn100.gyro", *dump],
            "hold_sun": ["sun_sensor.all", *dump],
            "no_hold": list(dump),
        },
        "SAFE_SUN_SEEK": {"wheels": ["wheels>=3"]},
    }


@dataclass
class FdirLimits:
    """Thresholds for ``FdirChecks``.

    The values are placeholders until the battery is chosen (HW) and OQ-4 is
    settled. The exit threshold sits above the entry threshold so a voltage
    hovering near one level can't flip low power on and off every tick.

    Attributes:
        low_power_enter_v: Bus voltage below this starts low power [V].
        low_power_exit_v: Bus voltage must rise above this to leave it [V].
    """

    low_power_enter_v: float = 3.4
    low_power_exit_v: float = 3.7


@dataclass
class ExecutiveParams:
    """All executive settings.

    Attributes:
        detumble_rate_threshold: Exit DETUMBLE below this |omega| [rad/s].
        detumble_hold_s: ... for this long [s].
        pointing_error_tolerance: "On target" attitude error [rad].
        rate_tolerance: "Settled" rate [rad/s].
        fdir_limits: Thresholds for FDIR checks.
        watchdog: Supervision settings per software task.
        health_read_timeout_s: A health sensor read slower than this is given up
            on, so a hung driver can't stop the heartbeat [s].
        health_stale_after_s: A health sample older than this is not used [s].
        bus_voltage_key: Entry of ``HealthInterface.read_power()`` that is the
            main bus voltage (HW).
        bus_current_key: Same, for the bus current (HW).
        deploy_inhibit_s: No deploy before this time since first boot [s].
        deploy_max_burn_s: Hard burn-time limit per attempt [s].
        deploy_max_attempts: Give up after this many attempts.
        boot_loop_resets: Resets within the window that count as a boot loop.
        boot_loop_window_s: Boot-loop window [s].
        boot_health_wait_s: How long BOOT waits for FDIR's first valid flags
            before moving on [s]. Bounded so a dead heartbeat can't hang BOOT.
        handler_fault_reset_ticks: Consecutive ticks with a handler fault
            before the executive asks for a reset. Only a SAFE that keeps
            failing can reach this: any other mode is quarantined into SAFE
            after its first fault.
        handler_fault_log_size: How many recent handler faults to keep.
        subsystems: Fault-containment settings per device (channels, recovery
            ladder, thresholds).
        blackout_allowance_s: Seconds of blackout each channel tolerates, per
            mode or ``MODE:SUBMODE``. Gates the recovery rungs.
        capability_requirements: Per mode or sub-mode, the named alternatives
            that each keep it running.
        max_degraded_s: A needed channel isolated this long forces a planned
            SAFE excursion, where recovery is unrestricted [s].
        common_cause_count: This many devices isolated together within
            ``common_cause_window_s`` is treated as one shared cause (power
            rail, bus), not separate faults.
        common_cause_window_s: See ``common_cause_count`` [s].
        safe_hold_max_rate: SAFE is not left while OPERATIONAL is impossible
            and |omega| is below this [rad/s]. Keep at or below the DETUMBLE
            exit threshold.
        safe_retry_s: An actuator not confirmed safed is told again after this
            long [s].
        startup_safe_timeout_s: Longest one startup safing call may take [s].
        startup_safe_attempts: Tries per actuator at startup.
        control_period_s: Control tick period [s].
        heartbeat_period_s: Heartbeat period [s].
        safe_slew_rate: Max SAFE sun-seek slew rate [rad/s]. Kept far below
            the OPERATIONAL limit so SAFE draws little wheel power.
        safe_gain_scale: Multiplier on the wheel PD gains while in SAFE.
        safe_min_dwell_s: Minimum time in SAFE before exit is considered [s].
            Prevents chatter at a threshold.
        safe_clear_hold_s: Every SAFE reason must stay cleared this long [s].
        safe_wheel_momentum_limit: Stop wheel sun-seeking above this
            |h_wheels| [N*m*s]; SAFE has no momentum dumping.
    """

    detumble_rate_threshold: Optional[float] = None
    detumble_hold_s: Optional[float] = None
    pointing_error_tolerance: Optional[float] = None
    rate_tolerance: Optional[float] = None
    fdir_limits: FdirLimits = field(default_factory=FdirLimits)
    watchdog: dict[str, WatchdogTaskParams] = field(default_factory=_default_watchdog)
    health_read_timeout_s: float = 0.2
    health_stale_after_s: float = 3.0
    bus_voltage_key: str = "bus_voltage_v"
    bus_current_key: str = "bus_current_a"
    deploy_inhibit_s: Optional[float] = None
    deploy_max_burn_s: Optional[float] = None
    deploy_max_attempts: Optional[int] = None
    boot_loop_resets: int = 3
    boot_loop_window_s: float = 600.0
    boot_health_wait_s: float = 5.0
    handler_fault_reset_ticks: int = 10
    handler_fault_log_size: int = 20
    subsystems: dict[str, SubsystemFdirParams] = field(default_factory=_default_subsystems)
    blackout_allowance_s: dict[str, dict[str, float]] = field(default_factory=_default_blackout_allowance)
    capability_requirements: dict[str, dict[str, list[str]]] = field(default_factory=_default_capability_requirements)
    max_degraded_s: float = 600.0
    common_cause_count: int = 2
    common_cause_window_s: float = 30.0
    safe_retry_s: float = 5.0
    safe_hold_max_rate: float = 0.02
    startup_safe_timeout_s: float = 1.0
    startup_safe_attempts: int = 3
    control_period_s: Optional[float] = None
    heartbeat_period_s: float = 1.0
    safe_slew_rate: Optional[float] = None
    safe_gain_scale: Optional[float] = None
    # Placeholders until the OQ-7 numbers are settled.
    safe_min_dwell_s: float = 120.0
    safe_clear_hold_s: float = 60.0
    safe_wheel_momentum_limit: Optional[float] = None
