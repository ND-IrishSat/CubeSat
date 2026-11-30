# State flow

Every state machine in the executive and control, drawn from the transition tables
in code.
Each diagram sits under a marker naming the table it documents.
`tests/unit/executive/test_state_flow_doc.py` fails if a diagram and its table
disagree, so change both together. Only edges (`A --> B`) are checked; labels
are free text.

Modes are the top-level states. Sub-modes, BOOT steps and SAFE phases are
separate machines that run *inside* one mode. See `conventions.md` for why we
say "mode" and not "state".

## Modes

FDIR (Fault Detection, Isolation, and Recovery) can force SAFE from any mode, and SAFE only leaves through DETUMBLE.
Every boot enters DETUMBLE, never "where we left off".

<!-- table: cloversat.executive.state_manager.MODE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> DETUMBLE : params ok, no boot loop
    BOOT --> SAFE : boot loop or bad params
    DETUMBLE --> ORIENT_TRANSITION : rates low for hold time
    DETUMBLE --> SAFE : FDIR
    ORIENT_TRANSITION --> OPERATIONAL : deployed, attitude valid, GPS fix
    ORIENT_TRANSITION --> DETUMBLE : rates high
    ORIENT_TRANSITION --> SAFE : FDIR
    OPERATIONAL --> SAFE : FDIR
    SAFE --> DETUMBLE : reasons cleared, hold time and dwell met
```

## OPERATIONAL sub-modes

SUN_POINT is home. The others preempt it and always return to it, never to each
other. How `OperationalMode` chooses is OQ-6.

<!-- table: cloversat.executive.state_manager.SUBMODE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> SUN_POINT
    SUN_POINT --> GPS_POINT
    SUN_POINT --> GROUND_POINT
    SUN_POINT --> MOMENTUM_DUMP
    GPS_POINT --> SUN_POINT
    GROUND_POINT --> SUN_POINT
    MOMENTUM_DUMP --> SUN_POINT
```

## BOOT steps

Steps that don't wait run back to back inside one tick. Only AWAIT_HEALTH
waits: for FDIR's first valid flags, or `boot_health_wait_s`, whichever is first.

<!-- table: cloversat.executive.boot_mode.BOOT_STEP_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> LOAD_STATE
    LOAD_STATE --> RESTORE_TIME : persistence.load()
    RESTORE_TIME --> RECORD_RESET : RTC time, or None
    RECORD_RESET --> VERIFY_PARAMS : history saved, boot loop evaluated
    VERIFY_PARAMS --> AWAIT_HEALTH
    AWAIT_HEALTH --> DONE : FDIR valid, or timed out
    DONE --> [*] : DETUMBLE, or SAFE
```

## SAFE phases

The exit needs CLEARING for `safe_clear_hold_s` and `safe_min_dwell_s` in SAFE.
A reason returning during CLEARING discards the hold timer. Sun-seek vs passive
is not a state; it is recomputed every tick from what is usable.

<!-- table: cloversat.executive.safe_mode.SAFE_PHASE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> ACTIVE
    ACTIVE --> CLEARING : FDIR valid and no reasons
    CLEARING --> ACTIVE : a reason returns, or FDIR invalid
    CLEARING --> [*] : hold and dwell met, exit to DETUMBLE
```

## SAFE reasons (`SafeReason`)

LOW_POWER, BOOT_LOOP, SUBSYSTEM_RECOVERY, CRITICAL_FAULT, ESTIMATOR_INVALID,
PARAMS_INVALID. FDIR raises them. BOOT_LOOP and PARAMS_INVALID are pure
functions of persisted history and params, so FDIR re-evaluates them every tick
and they clear on their own.

## Handler faults

Not a separate machine: it uses the SAFE edges above. If any handler call raises
(a bad param, a bug, a command for the wrong mode, an illegal `next_mode`
answer), `StateManager` records a `HandlerFault` and moves that mode to SAFE with
the reason `handler fault: <where>`. If SAFE itself raises, the tick returns a
bare SAFE command (no target) and the fault is recorded. After
`handler_fault_reset_ticks` faulting ticks in a row (`executive_reset_required`),
`main.py` stops kicking the hardware watchdog and the computer resets. Only SAFE
can get there: any other mode is in SAFE after its first fault, and the next tick
is clean.

Afterwards SAFE exits the normal way, so a persistent fault in another mode
retries about once per SAFE dwell period (about 2 minutes, since the hold and the
dwell overlap) instead of locking up. That cycle never resets the computer;
`fault_log` keeps the evidence.

## Low power (FDIR)

Hysteresis for `FdirFlags.low_power`. The exit threshold is above the entry
threshold, so between them the state holds. A voltage reading that is not a
finite number also holds it.

<!-- table: cloversat.executive.fdir_checks.POWER_STATE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> LOW : bus voltage below low_power_enter_v
    LOW --> NORMAL : bus voltage above low_power_exit_v
```

## Fault containment (FDIR)

Two machines per subsystem, run by `executive/fault_containment.py`. FDIR does
not guess the cause of a fault: it judges channels on what is observable, then
recovers the whole device with a ladder of actions (observe, resync, init,
reset, ...) ordered cheapest first and verifies after each. Which rung worked is
the diagnosis. SAFE is only forced when the current mode loses its capability,
a needed channel stays isolated past `max_degraded_s`, several devices fail
together, or an actuator can't be confirmed safed.

A **channel** (one sensor or axis) only decides whether it is used. One bad
sample costs nothing: DETECT falls back to HEALTHY on the next good one.

<!-- table: cloversat.executive.fault_containment.CHANNEL_STATE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> HEALTHY
    HEALTHY --> DETECT : first bad tick
    DETECT --> HEALTHY : a good tick
    DETECT --> ISOLATED : detect_ticks bad in a row
    ISOLATED --> HEALTHY : verify_good_samples good in a row
```

A **device** owns recovery. A rung runs only if every channel it blacks out
tolerates its `blackout_s` in the current mode (`blackout_allowance_s`); a mode
that can't spare it waits. A rung that fails, times out or doesn't verify sends
it back to ISOLATED for the next rung. DISABLED is not permanent: it retries
after `retry_s`, and is not saved across a reboot.

<!-- table: cloversat.executive.fault_containment.DEVICE_STATE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> HEALTHY
    HEALTHY --> DETECT : a channel is bad
    DETECT --> HEALTHY : channels recovered
    DETECT --> ISOLATED : a channel isolated
    ISOLATED --> RECOVERING : next rung fits the mode
    ISOLATED --> HEALTHY : channels recovered on their own
    ISOLATED --> DISABLED : ladder used up, or flapping
    RECOVERING --> HEALTHY : channels verified
    RECOVERING --> ISOLATED : rung failed, timed out, or did not verify
    DISABLED --> ISOLATED : retry_s elapsed
    DISABLED --> HEALTHY : channels recovered on their own
```

## Momentum dump (control)

Start/stop hysteresis on the size of the wheel momentum. Between the thresholds
the state holds.

<!-- table: cloversat.control.momentum_dump_law.DUMP_STATE_TRANSITIONS -->
```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> DUMPING : |h| above dump_h_start
    DUMPING --> IDLE : |h| below dump_h_stop
```
