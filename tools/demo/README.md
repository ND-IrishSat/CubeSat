# SHAMROCK banquet demo

A closed-loop attitude demo in a desktop window. The real pointing and
control code (`cloversat/control`) flies a simulated 2U CubeSat: sensor shims
feed a state estimate, the mode rules pick what to do, the controller
commands the wheels and magnetorquers, and the physics turns the spacecraft.
The window shows the spacecraft in 3D inside a flight-console layout.

Demo-only. Nothing here is flight code.

The same loop also runs in the browser console: see
[simulator/README.md](../../simulator/README.md) (`python -m simulator --open`).

## Quick start

From the repository root, once:

```sh
uv pip install --python .venv/bin/python pygame PyOpenGL pyquaternion matplotlib
```

(The project venv was made with uv and has no pip. With a pip-based venv,
`.venv/bin/pip install pygame PyOpenGL pyquaternion matplotlib` does the same.)

Then:

```sh
.venv/bin/python -m tools.demo.run_demo
```

Modes are chosen by the real executive (`cloversat/executive`); presets only
choose where the run joins the normal sequence:

| Preset | Starts in | What happens |
|---|---|---|
| `normal` (default) | BOOT, launch tumble | Boot, detumble until stable, orient to the sun, then operational (sun point, the Notre Dame pass, a GPS fix). |
| `detumble` | DETUMBLE, launch tumble | Detumbles until stable, holds, restarts. |
| `operational` | OPERATIONAL, on the sun, stored wheel momentum | Momentum dump, sun point, the pass, a GPS fix. |
| `pass` | DETUMBLE, at rest | The original pass segment. |

## Options

| Command | Effect |
|---|---|
| `--preset normal\|detumble\|operational\|pass` | Where to start (default `normal`). |
| `--duration 70` | On-screen length of the run, which sets the constant speed-up. |
| `--theme light` / `--theme dark` | Console colors (dark is the default; toggle in the window). |
| `--size 1920x1080`, `--fullscreen` | Window size. |
| `--headless` | No window; print a text log of the run (works with `--preset`). |
| `--screenshot out.png --screenshot-t 1100` | Save one frame at that sim time and exit. |

In the window, use the on-screen controls or keys: **Space** pause,
**R** restart, **T** light/dark, **1** normal, **2** detumble, **3** operational, **[** / **]** slower
or faster (half, normal, double), **Esc** quit.

## What is on screen

- **3D view.** True attitude (solid box) and target attitude (cyan outline),
  sun and station directions, solar panel and comm antenna facing, body axes,
  one circle per wheel colored by how close it is to its speed limit. The key
  in the corner lists every color. Status pills along the bottom.
- **Mode lights.** The active mode is lit and pushed in. "Why" in the view
  says what triggered the last change.
- **Pointing error dial,** 0 to 10 deg, with the aim angle for the mode.
- **Wheel and torquer gauges.** LED ladders: wheel speed (+/-1000 RPM full
  scale, red near the limit) and commanded dipole per coil.
- **Readouts.** Body rate, field strength, wheel momentum, GPS fix age.

## How it fits together

```
inputs.py      orbit aimed at Notre Dame, sun, magnetic field, station geometry, noise
physics.py     rigid body + reaction wheels (+ magnetorquer torque m x B)
sensors.py     gyro, GPS, sun sensor, magnetometer shims behind the real interfaces
run_demo.py    one tick: sensors -> estimate -> executive StateManager -> targets -> Controller
               -> wheel allocation + coil voltages -> coils -> physics; presets
display.py     window, 3D scene, input handling
console_ui.py  the console around the 3D view (drawing only)
```

Flight code it runs unchanged: `Controller` (`control/controller.py`),
`attitude_pd_law`, `bcross_law`, `momentum_dump_law`, `allocate_wheel_torque`,
`sun_target`, `ground_target`, `gps_target`, `condition_sun`, and the
quaternion and pointing geometry. The coil model is
`devices/sim/torquer_sim.py` (voltage in, R-L current, dipole out).

Realism: the normal, detumble and operational presets run the real-world model
(`DemoScenario.epoch_utc`): J2 orbit, real Earth orientation and sun, eclipses,
the comm-beam downlink check and the GPS antenna model (see
`simulator/README.md`). The `pass` preset and his original tests use the simple
model (circular orbit, fixed sun, GPS always locked).

Stand-ins, all marked in the code: attitude comes from truth plus noise (no
filter yet), the field is a tilted dipole, the sun sensor has no field-of-view
limit, antenna beam widths are placeholders in `demo_profile.py`, and
dipole-to-voltage allocation lives in `run_demo.dipole_to_volts` until
`control/torquer_allocation` is written.

## Mode rules

The handlers in `cloversat/executive/` decide. Thresholds come from
`ExecutiveParams` (set for the demo in `run_demo.demo_executive_params`) and
`ControlParams` (dump band); all are placeholders.

| From | To | When |
|---|---|---|
| Boot | Detumble | start-up checks done (`boot_mode.py`) |
| Detumble | Orient | body rate under 0.5 deg/s for 5 s |
| Orient | Operational | sun error under 3 deg for 5 s, attitude and orbit valid |
| Orient | Detumble | body rate over 30 deg/s (control lost) |
| Sun point | Ground point / Momentum dump / GPS point | station visible / momentum over the start level / fix older than the refix period, in that priority |
| any sub-mode | Sun point | its reason ends, or a pass begins |

## Tuning the presets

`PRESETS` in `run_demo.py` sets each start (initial mode, tumble rate, stored
wheel speeds), when the pass happens, and the GPS refix period. The dump band and gains are in `cloversat/config/demo_profile.py`. The
coils remove only about 1e-6 N*m*s per second, so dumps are slow; keep the
stored momentum just above the start level.

## Fonts and the monogram

Licensed Galaxie Polaris files go in `fonts/` (see the README there). The
Notre Dame monogram in `assets/` is drawn unaltered.

## Tests

```sh
.venv/bin/python -m pytest tests/unit/demo tests/unit/control
```

`test_scenarios.py` runs the normal, detumble and operational presets (about a minute).
