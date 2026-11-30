# executive/ — Layer 1

Runs the spacecraft: startup, operating modes, health, fault recovery,
deployment, saved state and telemetry. It reads `StateEstimate` and FDIR flags
and gives control a `ModeCommand`. Mode decisions **never** use sim truth.

- Fault handling: [docs/fdir.md](../../docs/fdir.md)
- SAFE, resets, startup: [docs/safety.md](../../docs/safety.md)
- State diagrams: [docs/state_flow.md](../../docs/state_flow.md)
- Before final: [docs/finalization_checklist.md](../../docs/finalization_checklist.md)

## Tasks (`main.py`)

`main.py` alone loads a profile (`flight`, `sim`, `bertha`) and builds the
modules. Tasks share only queues or a state snapshot.

| Task | Rate | Does |
|---|---|---|
| Control loop | 10–20 Hz | devices → estimator → state manager (~1 Hz) → controller → allocation → actuation scheduler → devices |
| Heartbeat / FDIR | 1 Hz | health report → FDIR → recovery executor → watchdog kick |
| Telemetry | event / periodic | queues records for comms |
| Slow I/O | async | GPS parsing, persistence writes |

## Modes

`StateManager` calls one injected `ModeHandler` per mode. Every boot goes
through DETUMBLE.

| Mode | Behavior | Exit |
|---|---|---|
| BOOT | Load state, restore time, verify params, wait for FDIR | DETUMBLE or SAFE |
| DETUMBLE | Torquers only (B-cross, B-dot backup) | Rates low for N s (OQ-4) |
| ORIENT_TRANSITION | Deploy, acquire attitude (OQ-5), GPS fix | Deployed + attitude + fix |
| OPERATIONAL | SUN_POINT (inertial hold in eclipse); GPS_POINT, GROUND_POINT, MOMENTUM_DUMP preempt and return (OQ-6) | FDIR → SAFE |
| SAFE | Passive; recovery and recharge | Reasons clear → DETUMBLE |

## Deployment

`deployment_sequence.py` (not built): preconditions (inhibit timer, not
deployed, attempts left) → `prepare` → verify → `deploy` → confirm → save, with
`safe()` in `finally`. It must never fire again once confirmed.

## Files

| Status | Files |
|---|---|
| Built, tested | `state_manager`, `boot_mode`, `persistence`, `param_checks`, `fdir_checks`, `fault_containment`, `recovery_executor`, `actuator_safing`, `heartbeat`, `watchdog_supervisor` |
| Partial | `safe_mode` (no sun-seek) |
| Stub | `main`, `deployment_sequence` |
| Stub, blocked | `detumble_mode` (OQ-4), `orient_transition_mode` (OQ-5), `operational_mode` (OQ-6), `telemetry` (OQ-8, OQ-9) |

## Legacy mapping

| Legacy (`simulator.py`) | Now |
|---|---|
| `detumble` | DETUMBLE (exit on sensed data, not true state) |
| `idle` | SUN_POINT with eclipse hold |
| `target_point` | wheel PD behind GPS_POINT / GROUND_POINT |
| `point` (nadir) | archived |
| `demagnetize` | part of `control/actuation_scheduler.py` |

# State/Mode Conditions

X = Potentially used (supplement), N = Neccessary

Pointing/Operational
Sensors | Sun Point | GPS Point | Ground Point | Momentum Dump | Low Power
| --- | --- | --- | --- | --- |  --- |
Sun Sensor | N | X | X | -- | -- |
Gyroscope | X | N | N | X | -- |


