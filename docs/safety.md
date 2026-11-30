# Safety: SAFE mode, resets and startup

Fault detection and recovery: [fdir.md](fdir.md). State diagrams:
[state_flow.md](state_flow.md). Numbers are placeholders from `ExecutiveParams`.

**Not wired yet:** `main.py` is a stub, so nothing below runs outside tests.

## Responses, mildest first

1. Isolate a channel and recover its device; the mode carries on.
2. Run on another sensor set, or block one OPERATIONAL sub-mode.
3. SAFE.
4. Reset the flight computer (only for software or memory faults).

## SAFE mode

- **Entry:** any FDIR reason from any mode, a boot loop or bad params at BOOT,
  or a mode handler raising.
- **Behavior:** passive, needing no sensor or actuator. A slow sun-seek (not
  built) would additionally need no active reason, valid attitude, rates and
  wheels, 3 healthy wheels, power, and momentum below a limit.
- **Exit:** to DETUMBLE once every reason has been clear for 60 s, after at
  least 120 s in SAFE. All recovery blackouts are allowed here.

## Handler faults

An exception in a mode handler moves that mode to SAFE and is logged (last 20).
10 faulting ticks in a row request a reset; only a broken SAFE can reach that. A
mode that crashes on every entry cycles through SAFE about every 2 minutes.

## Watchdog and reset

Each task calls `check_in`. Once per second the heartbeat task collects health,
runs FDIR, and calls `kick_if_healthy`.

| Task | Late / stalled | Critical |
|---|---|---|
| control | 0.5 s / 3 s | yes |
| telemetry | 10 s / 60 s | no |
| slow_io | 5 s / 30 s | no |

**Kicking stops only if** a critical task is stalled, params changed in memory,
or SAFE keeps faulting. A hung heartbeat also stops it. Failed devices, low
power and a dead health sensor never do: a reset wouldn't fix them and could
loop.

When kicks stop, the Pi's hardware timer expires and resets the computer: no
shutdown, no save, no `safe()`. Memory is lost; saved state survives. A fault
that survives the reset repeats it.

Health reads time out after 0.2 s so a hung sensor can't block the kick. A bad
reading is reported as unknown, never replaced with an old value.

## Startup order

1. Buses up, including recovering a stuck I2C bus (not built).
2. `safe_actuators`: `init()` then `safe()` on deployable, wheels and torquers,
   one at a time, 1 s timeout, 3 tries. Failures go to FDIR.
3. BOOT: load state, restore time, record the reset, verify params, wait up to
   5 s for FDIR. Then DETUMBLE, or SAFE on a boot loop or bad params.

## Actuator safe states

| Actuator | `safe()` |
|---|---|
| Torquers | Coils off |
| Wheels | Stop driving: coast, never brake (braking dumps momentum at once) |
| Deployable | Disarm, burn circuit off |

## Other boards during a reset

A computer reset does **not** reset them (unverified on hardware):

- Outputs stay as last commanded (a PWM expander keeps driving).
- A transfer cut mid-way can leave the I2C bus stuck until it is clocked free or
  the board loses power. Recovering the bus changes no outputs.
- Undriven GPIO lines need pull resistors to their safe level.

**Open, needs the board teams:** each actuator board should protect itself when
it stops hearing from the computer. Proposed HOLD state: torquers off, burn off,
wheels hold speed.

## Stored state and params

- `PersistedState`: three CRC-checked copies, newest valid wins. If none is
  valid, nothing in it is trusted, including `deployed`.
- Params are validated at BOOT and every tick. A checksum change after boot
  means memory corruption: SAFE, then reset. Code that handles bad params never
  raises on them.
