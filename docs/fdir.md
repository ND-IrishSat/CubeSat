# FDIR: fault detection, isolation and recovery

Code: `executive/fdir_checks.py`, `fault_containment.py`,
`recovery_executor.py`. State diagrams: [state_flow.md](state_flow.md). What
happens in SAFE and on reset: [safety.md](safety.md). Numbers below are
placeholders from `ExecutiveParams`.

## How it fits together

Each tick FDIR takes the health report, the estimate, the active mode, channel
readings and past action results. It returns `FdirFlags`. It never touches
hardware: the state manager acts on the flags, and an executor performs the
requested actions.

```
readings ─► FDIR ─► flags ─► state manager (SAFE?)
              ▲        └──► actions ─► executor ─► drivers
              └──────────── results ◄─────────┘
```

`evaluate` never raises on a bad param. Containment is skipped unless
`observations` is passed.

## SAFE reasons

| Reason | Raised when | Clears when |
|---|---|---|
| `LOW_POWER` | Bus voltage < 3.4 V | > 3.7 V (an unreadable voltage holds the last state) |
| `ESTIMATOR_INVALID` | Attitude or rates invalid in OPERATIONAL | Estimate valid, or no longer in OPERATIONAL (in SAFE it is only logged) |
| `SUBSYSTEM_RECOVERY` | The mode lost its capability; or a needed channel isolated > 600 s; or in SAFE while OPERATIONAL is impossible and rates are known < 0.02 rad/s | The condition ends |
| `CRITICAL_FAULT` | A critical task stalled; or 2+ devices isolated within 30 s (shared cause); or an actuator not confirmed safed | The condition ends |
| `BOOT_LOOP` | 3 boots within 600 s | The window slides past them |
| `PARAMS_INVALID` | A param fails validation, or params changed in memory since boot (also requests a reset) | Reset, or never for a bad config |

A fault the mode can live without raises nothing.

## Judging a channel

A channel is one sensor or actuator axis. No root cause is sought.

- **Bad:** invalid, stale or missing > 3 s, non-finite, or 20 identical values.
- **Ignored:** `saturated`, `blanked` (disturbed on purpose, e.g. mag during
  torquer firing), `unavailable` (e.g. sun sensor in eclipse), or during a
  deliberate recovery blackout. `unavailable` also doesn't count as usable.
- 3 bad ticks in a row isolate it. 5 good readings restore it.
- Don't pass `value` for signals that are legitimately constant (a stopped
  wheel, an unpowered coil), or they look frozen.

## Recovering a device

The ladder is tried cheapest first and verified after each rung. The rung that
works is the diagnosis. Recovery acts on the whole device.

| Device | Channels | Ladder (blackout) |
|---|---|---|
| `vn100` | gyro, mag, accel | observe, resync (0.1 s), init (3 s), reset (5 s) |
| `wheels` | roll, pitch, yaw, skew | observe, init (2 s) |
| `torquers` | x, y, z | observe, init (1 s) |
| `sun_sensor` | all | observe, init (1 s) |

- A rung runs only if its blackout fits the mode's allowance (below). Otherwise
  it waits; past 600 s the spacecraft goes to SAFE to do it.
- No rung runs while the broken channel can't be checked (eclipse).
- **DISABLED** after the ladder is used up, or 3 isolations in 30 min. Retried
  every 30 min. Not saved across a reboot.
- A lost actuator axis is immediately told `safe:<axis>`; healthy axes keep
  running. A `safe` that fails is re-sent every 5 s until it works.

| Mode | Blackout allowed |
|---|---|
| BOOT, SAFE | Anything |
| SUN_POINT | 5 s, except wheels |
| GPS_POINT | gyro and mag 3 s; torquers, accel |
| GROUND_POINT | torquers, accel |
| MOMENTUM_DUMP | accel |
| DETUMBLE | accel, sun sensor |
| ORIENT_TRANSITION | none |

Wheel `init` therefore only happens in BOOT or SAFE.

## What each mode needs

Alternatives are listed most preferred first; any one suffices. "3 wheels" is
any three of roll, pitch, yaw and skew.

| Mode / sub-mode | Alternatives | If none |
|---|---|---|
| DETUMBLE | mag + 3 torquers | SAFE |
| ORIENT_TRANSITION | gyro + mag; mag + sun sensor | SAFE |
| SUN_POINT | sun sensor + gyro + 3 wheels; sun sensor + mag + 3 wheels; **ephemeris:** gyro + mag + valid orbit + 3 wheels | SAFE |
| GPS_POINT | gyro + 3 wheels | Blocked |
| GROUND_POINT | gyro + valid orbit + 3 wheels | Blocked |
| MOMENTUM_DUMP | mag + 3 torquers + 3 wheels, holding attitude with gyro or sun sensor if either works | Blocked |
| SAFE sun-seek | 3 wheels | Stays passive |

- SUN_POINT is home: only losing it makes OPERATIONAL impossible. `available_submodes`
  tells the handler what it may use and which alternative each would run on.
- BOOT and SAFE are judged by DETUMBLE's needs.
- Ephemeris pointing covers eclipse and a failed sun sensor: sun direction from
  time and orbit, attitude from gyro + mag.
- An invalid estimate during MOMENTUM_DUMP is only logged; attitude is restored
  afterward. The wheels are fed the torquers' torque (`momentum_dump_law`), with
  or without attitude hold.
- Gyro and mag share the VN-100, so losing the whole device loses both.
- An alternative is listed only if something would catch it not working (here,
  estimator validity).

## The wheels

Roll, pitch and yaw on the body axes, plus a skew wheel with an equal share on
all three (to be confirmed with hardware). If an axis wheel fails, the skew
wheel covers it with 1/√3 of its torque and momentum on that axis, and the other
two spend some capacity canceling the rest.

## Actions and drivers

Drivers list actions in `recovery_actions()`: `safe`, `safe:<axis>`, `resync`,
`init`, `reset`, `power_cycle`. The executor runs them on one thread per device
with a timeout. A hung call leaves its device busy; `power_cycle` still runs,
and `safe` requests queue.

## Not yet true

- Nothing feeds FDIR outside tests: `main.py` is a stub and no driver offers
  recovery actions.
- Control doesn't exclude lost axes or hold still on an invalid estimate.
- No estimator that runs without the gyro or by ephemeris. The OPERATIONAL
  handler doesn't read `available_submodes`.
- Not monitored: GPS, power/health sensor, storage, clock, radio, deployable
  (startup safing only).
- Plausible but wrong data (flipped axis, bias jump) is not detected.

Full list: [finalization_checklist.md](finalization_checklist.md).
