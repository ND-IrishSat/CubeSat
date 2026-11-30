# simulator

The SHAMROCK simulator console: a local web app that runs the banquet demo
loop (`tools/demo`) and shows it live in the browser, with the Earth and orbit
view and a close-up of the satellite.

Ground tooling only. Nothing in `cloversat` imports this folder; removing it
removes the server and all web tooling.

## Quick start

From the repository root.

1. Python packages (once). The project venv was made with uv:

   ```sh
   uv pip install --python .venv/bin/python -e ".[dev]"
   ```

2. Build the console (once, and again after UI changes). Needs Node 20+:

   ```sh
   cd simulator/web && npm install && npm run build && cd ../..
   ```

3. Run:

   ```sh
   .venv/bin/python -m simulator --open
   ```

   This serves the console at <http://localhost:1842> and opens it. Ctrl+C
   stops it.

## What it shows

One orbit view (Earth, orbit, Notre Dame, the spacecraft) with a small icon of
the desired attitude, the mode chain, the pointing-error dial, body rate, wheel
speeds, and status pills.

Modes are chosen by the real executive (`cloversat/executive`: the state
manager with the BOOT, DETUMBLE, ORIENT_TRANSITION, OPERATIONAL and SAFE
handlers). Nothing overrides them; the scenario buttons only choose where to
join the normal sequence, and each one restarts the run there:

| Scenario | Starts in | What happens |
|---|---|---|
| Normal | BOOT, tumbling after launch | Boot checks, detumble (B-cross) until the rates are low, orient to the sun, then operational: sun point, a Notre Dame pass (ground point), a GPS fix (GPS point). |
| Detumble | DETUMBLE, a random launch tumble (6-12 deg/s) | Detumbles until stable, shows "Stable" for 3 s, then starts over with a new tumble. |
| Operational | OPERATIONAL, pointed at the sun, stored wheel momentum | Momentum dump, sun point, the pass, then a GPS fix. |

## Real-world model

- **Orbit:** 500 km, 51.6 deg, integrated with gravity plus J2, continuous (it
  never resets, except the Detumble scenario). The first pass is aimed over
  Notre Dame so it comes soon; later passes happen wherever the orbit puts them
  (about every 95 minutes when the ground track lines up).
- **Earth and sun:** sim time 0 is 2026-11-30 15:00 UTC; Earth turns from its
  real orientation (GMST) and the sun is the real sun for that date, with
  eclipses (Earth's shadow).
- **Antennas (no uplink):** the comm patch has a narrow beam (10 deg
  half-angle, placeholder). "Downlink" means the station is above its 10 deg
  mask and inside that beam, so it can hear the satellite; nothing is
  established. Ground point starts when the station clears the horizon, so the
  slew is done before coverage starts.
- **GPS:** the receiver only tracks with zenith inside its patch's cone
  (45 deg half-angle, placeholder) and needs about 30 s of sky to get a fix.
  Between fixes the orbit estimate is carried forward (gravity + J2). GPS point
  starts when the fix is over an hour old and ends on a real new fix.
- **Sun sensor:** blind in eclipse; sun point then uses the predicted sun.

Speed is 10x, 50x, 100x or 250x sim seconds per wall second. At 250x the
control and physics step grows from 0.1 s to 0.25 s so the loop can keep up
(same mode sequence, pass pointing within about 0.1 deg). On a busy machine
(other apps using the CPU) the achieved speed can fall below the setting.
Normal starts from a fixed 10 deg/s launch tumble (a common design tip-off
rate) and detumbles in about 48 sim minutes (about 30 s at 100x), before its
Notre Dame pass. The Detumble scenario draws a new tumble each run: a random
direction at 6-12 deg/s. Its length varies a lot, from minutes to over an hour,
because B-cross can only remove the spin across the magnetic field, so it
depends mostly on how the spin axis lines up with the field.

The console shows the run slightly behind live and blends between frames, so
motion stays smooth; a replay bar covers the last minute (view-only: the sim
doesn't restart from a past state). See `simulator/web/README.md`.

The Earth camera keeps the spacecraft's side of the Earth in view until you
drag or zoom it; double-click the view, or pick Earth again, to go back to
tracking.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--scenario normal\|detumble\|operational` | `normal` | Where to start (switchable in the console). |
| `--speed 10\|50\|100\|250` | `50` | Sim seconds per wall second. |
| `--paused` | off | Start paused. |
| `--write-log` | off | Write the log to `logs/demo/` (also at `/api/export.csv`). |
| `--port` | `1842` | Port for the console and API. |
| `--api-only` | off | Serve only `/api` (for the Vite dev server). |
| `--open` | off | Open the browser. |

## Working on the console

```sh
.venv/bin/python -m simulator --api-only --port 1843   # terminal 1
cd simulator/web && npm run dev                         # terminal 2: http://localhost:1842
```

## How it fits together

```
tools/demo/run_demo.py   DemoLoop: sensors -> estimate -> executive (state manager) -> targets
                         -> Controller -> wheels + magnetorquers -> physics
simulator/server.py      runs DemoLoop on a thread at the chosen speed; /api routes
simulator/web/           the console (Vite, React, three.js)
```

API: `GET /api/config`, `GET /api/stream` (Server-Sent Events, one frame per
event), `POST /api/command` (`play`, `pause`, `scenario`, `speed`, `reset`,
`disk`, `mark`), `GET /api/export.csv`. The server binds to localhost and
rejects commands from other websites.

The native pygame window (`python -m tools.demo.run_demo`) runs the same loop.

## Tests

```sh
.venv/bin/python -m pytest tests/unit/simulator tests/unit/demo
```
