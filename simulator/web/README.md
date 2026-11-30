# SHAMROCK Simulator: web console

The browser front end for the SHAMROCK CubeSat attitude simulator (IrishSat).
The flight software runs its normal mode logic; this console shows what it is
doing, lets you restart a run in one of three scenarios, and sets the pace. It
talks to the Python simulator over a small HTTP API and never invents data:
with the simulator stopped, the console says "Simulator offline" and
reconnects on its own.

There are no pointing overrides. The modes switch the way the flight code
switches them; a scenario only picks where the run starts.

## What is on the console

- **Nameplate**: monogram, SHAMROCK, the mission clock (T+HH:MM:SS since the
  scenario started), the simulated UTC date and time (for example
  2026-11-30 16:12:05Z, shown when the frame carries `utc`), the run pill (Running, Paused, Connecting, Offline), and
  the light/dark toggle.
- **Orbit view** (the one 3D view): textured Earth turning with the Earth
  rotation angle, lit by the real sun direction on the day side and faintly
  self-lit so the landmasses still show on the night side; atmosphere, stars,
  the orbit ring and a fading trail (cleared when a run restarts), the Notre
  Dame ground station, and the spacecraft at its real attitude.
  - **Camera** (sliding selector, top right of the view): **Earth** keeps
    the spacecraft's side of the globe in view until you drag or zoom
    (double-click to track it again); **Follow** rides a short way behind and above the spacecraft
    along its orbit, looking at it with the Earth in frame. Switching glides
    between the two. In either, drag to turn the camera (around the
    spacecraft in Follow), scroll or pinch to zoom.
  - **What the spacecraft points at**, drawn around it in both cameras:
    - Comm patch beam: a narrow gold cone along the comm-patch boresight
      with half-angle `comm_half_beamwidth_deg`. Where it meets the Earth it
      stops, so its rim traces the beam's footprint on the ground; during a
      ground pass the footprint sits on Notre Dame.
    - Line of sight to the station (while the station is above the
      horizon): green and solid while the station hears the spacecraft
      (`downlink`), gray and dashed otherwise.
    - GPS cone: a wider sky-blue cone along the GPS-patch boresight with
      half-angle `gps_half_fov_deg`, brighter while the receiver is locked,
      plus a thin zenith ray (straight up from the Earth's center), so you
      can see whether zenith is inside the cone.
    - Sun: a yellow ray toward the sun (gray and dashed in eclipse) and the
      solar-panel normal as an ND bright blue arrow. In sun point the two lie
      on top of each other, with the sun ray running past the arrow tip.
      While the active mode aims at the sun (orient, sun point, momentum
      dump) the ray is thicker, brighter, and long enough to reach toward the
      edge of the view.
  - **Sun marker**: the sun is a glowing disc labeled "Sun" when it is in
    view (a sun icon marks it while the Earth hides it); when it is off-screen
    or behind the camera, a sun icon with an arrow sits on the view border at
    the point toward it. All of these are dimmed and labeled "Sun (eclipse)"
    in eclipse.
    - Cone and ray lengths, the spacecraft size, and the station marker are
      set per camera, so the beams read in Follow without swamping the Earth
      view.
  - Solar panels: four deployed panels (placeholder layout until the team
    confirms it), each the size of a long side face, hinged at the edges of
    the face whose normal is `panel_normal_body` (+Z now) and folded out flat
    in its plane like a cross. Cell side ND bright blue with a cell grid,
    back and frame light aluminum. The layout comes from `panel_normal_body`
    and `dimensions_m` (`panelLayout()` in
    `src/components/orbit/spacecraft.ts`), so a new normal moves the panels.
  - Body faces: comm patch gold; GPS patch a small sky-blue square at the
    center of its face (between the panel hinges). Body axes are the red
    (X), violet (Y), and light gray (Z) arrows, long enough to clear the
    panels.
- **Desired-attitude inset** (bottom-left corner of the orbit view): a small
  drawing of the 2U satellite at the attitude the controller wants
  (`q_target`), with the deployed panels' cells in ND bright blue, the
  comm-patch face in gold, and the GPS patch in sky blue, over a faint
  outline (panels included) of
  where it points now (`q`). A small ray and dot mark what the active mode
  aims at: the sun (yellow) in sun point, momentum dump, and orient; the
  station (gold, like the comm patch) in ground point; zenith (sky blue, like
  the GPS patch) in GPS point. There is no marker without a target.
  The caption gives the error in degrees, or "No target" (dimmed) when there
  is none, as in detumble.
- **Controls**, under the view:
  - Run/pause (round key).
  - **Scenario** sliding selector. Choosing one switches the run to that
    scenario from its start:
    - **Normal**: boot → detumble → orient → operational.
    - **Detumble**: from launch until stable; it then loops.
    - **Operational**: starts in operational and cycles the pointing modes.
  - **Restart** key: runs the selected scenario again from its start.
  - **Speed**: 10×, 50×, 100×, 250× or 500× sim time over wall time.
- **Replay bar**, between the view and the controls: covers the last minute
  of running (wall time; pauses don't use it up). Drag it back, or use the
  arrow keys (1 s), Page Up/Down (10 s) and Home/End, and the run pauses and
  the whole console shows that moment; the nameplate pill reads "Replay".
  In replay the run key plays the replay forward from the playhead (at the
  pace it was first shown) or pauses it; when playback catches up it goes
  live and the run resumes. Beside it, the gold **Live** key jumps straight
  back to live. Replay is view-only: the sim doesn't restart from the past state.
  Changing scenario or Restart leaves replay and clears the buffer.
- **Key** (top-left corner of the orbit view, click to fold): what each beam,
  cone, ray and axis color means.
- **Smoothing:** `src/lib/playback.ts` is the one place that decides which
  frame the console shows. It shows the view a short, adaptive delay behind
  live and blends the two frames around the playhead
  (`src/lib/interpolate.ts`): position along the orbit curve, attitude by
  shortest-path slerp, Earth angle and sun direction smoothly, readouts
  linearly; modes and pills switch when the playhead reaches them.
- **Instruments**, in the right column:
  - **Mode flow** (read-only): Boot › Detumble › Orient › Operational as a
    chain of lights (the active one pushed in with a gold LED), the four
    pointing modes under Operational (Sun point, Momentum dump, Ground point,
    GPS point), and a separate red Safe lamp that lights only in SAFE. "Why"
    gives the reason for the last change. A green "Stable" pill shows when the
    detumble scenario has finished and is about to loop.
  - **Pointing error**: LCDs for the error (large; "—" with no target, as in
    detumble), the aim angle and the body rate, with what is being aimed (for
    example "Solar panel to sun") beside the heading. Under them, two strip
    charts over the buffered history: the error on top (log scale in whole
    decades, about 0.01° to 180°, fitted to the data, with the on-target band
    under 1° shaded green; a gap and "No target" while there is no target)
    and the body rate below it (log scale, about 0.001 to 100 °/s, so
    detumble shows as the rate falling decade by decade).
  - **Reaction wheels**: LCDs for W1, W2 and W3 (rpm) in their trace colors
    (blue, orange, reddish purple, colorblind-safe), and a chart of all three
    with a zero line. The y axis is symmetric and fits the speeds in view
    (at least ±50 rpm); once they reach half the wheel limit it shows ±the
    limit as red dashed lines, and until then the limit is written in the
    corner. A red "Saturated" pill replaces the heading note when a wheel is
    at its limit.
  - **Graphs** (`src/lib/graph.ts`, canvas): the x axis is sim time, marked
    back from the right edge ("now", or "playhead" in replay; for example
    −10m, −5m). The window is the shortest of 1 min to 6 h that holds the
    whole replay buffer (about a minute of running), so it adapts to the sim
    speed; in replay the right edge follows the playhead at the same scale.
    The graphs read the history from `playback.visitHistory()` and clear when
    the buffer does (new scenario, restart, offline). Each trace is reduced
    to a few points per device pixel and redrawn on animation frames only
    when the displayed frame changes. Colors are the `--graph-*` and
    `--trace-*` tokens.
  - **Status pills**: station in view or below the horizon; Downlink (green)
    or No downlink (gray); pointing state (Detumbling with no target, On
    target under 1°, Settling under 5°, Slewing); GPS lock (blue) or GPS
    searching (gray); Sunlit (gold) or Eclipse (gray); torquers on or off.

There is no uplink in the simulation. "Downlink" means only that the station
can hear the spacecraft: the station is above its 10° elevation mask and
inside the comm patch beam. The console never calls it a link or a
connection.

This folder lives at `simulator/web` in the repository. It is self-contained:
nothing here imports from, or writes to, the rest of the project.

## Prerequisites

- Node 20 or newer (with npm)
- The Python simulator, for live data

## Commands

Run these from `simulator/web`.

| Command | What it does |
| --- | --- |
| `npm install` | Install dependencies (once). |
| `npm run dev` | Dev server with hot reload on <http://localhost:1842>. The port is fixed (`strictPort`), so nothing else may hold 1842. |
| `npm run build` | Type-check, then build to `simulator/web/dist`. |
| `npm run typecheck` | `tsc --noEmit` only. |
| `npm run preview` | Serve the built `dist` on port 1842 (still proxies `/api`). |

### Development

The dev server proxies `/api` to `http://127.0.0.1:1843`, so start the
API-only backend first, from the project root:

```sh
python -m simulator --api-only --port 1843
```

then, in `simulator/web`:

```sh
npm run dev
```

and open <http://localhost:1842>.

### Normal use

`npm run build` writes the static site to `dist`. The Python server serves that
folder and the API from one port (1842), so one command runs everything:

```sh
npm run build          # in simulator/web
python -m simulator    # from the project root; open http://localhost:1842
```

The UI only requests relative URLs and expects to be served from the site root
(`/`). Paths the server does not have, such as an absent
`/models/spacecraft.glb` or licensed font, should answer 404 rather than
`index.html`.

## API used

- `GET /api/config`: name, orbit, station, spacecraft (dimensions, face
  normals, wheel speed limit, `comm_half_beamwidth_deg`,
  `gps_half_fov_deg`), `scenarios` (`name`, `label`, `start`,
  `detail`), `speeds`, `modes` and `submodes` (`key`, `label`).
- `GET /api/stream`: Server-Sent Events, one frame per message: time
  (`t`, `t_rel`), `running`, `scenario`, `speed`, `mode`, `submode`, `reason`,
  `stable`, `earth_angle`, position and velocity (ECI), attitude `q` and
  `q_target`, `err_deg`, `aim_label`, `aim_deg`, `rate_dps`, wheel speeds and
  saturation flags, `torquers_on`, sun and station vectors, station
  visibility, `utc` (seconds since the Unix epoch, or null), `eclipse`,
  `downlink`, `comm_off_boresight_deg`, `gps_locked`, `gps_off_zenith_deg`,
  `gps_fix_age_s`, and `rate_actual`. Keys the UI does not know are ignored;
  if one of the newer keys is missing, its pill reads "no data".
- `POST /api/command` with `{"cmd", "value"}`: `play`, `pause`,
  `scenario` (a scenario name; restarts the run there), `speed` (one of
  `config.speeds`).
- `GET /api/export.csv` is still served by the simulator; the console has no
  control for it.

## Folder map

```
simulator/web
├── index.html              page shell; sets the theme before first paint
├── components.json         shadcn-style settings (style base-nova, CSS variables)
├── vite.config.ts          port 1842, /api proxy, "@" alias for src
├── public/
│   ├── favicon.svg
│   ├── textures/earth.jpg  Earth day texture (equirectangular, Greenwich centered)
│   ├── fonts/galaxie-polaris.css   @font-face rules for the licensed fonts
│   ├── fonts/licensed/     drop licensed .woff2 files here (git-ignored)
│   └── models/             optional spacecraft.glb (see below)
└── src/
    ├── main.tsx, App.tsx   entry and page layout
    ├── index.css           theme tokens and every component recipe
    ├── assets/             the Notre Dame monogram
    ├── lib/
    │   ├── api.ts          API types and client
    │   ├── reference.ts    what the active mode aims at (sun, station, zenith)
    │   ├── sim-store.ts    connection: config fetch, stream, offline, retry
    │   ├── commands.ts     send a command, toast on refusal
    │   ├── use-reconciled.ts  optimistic value that yields to the stream
    │   ├── frames.ts       ECI to three.js frame math, orbit ring
    │   ├── status.ts       status pills derived from a frame
    │   ├── format.ts       numbers, units, clocks
    │   ├── graph.ts        strip-chart canvas, scales and traces for the instrument graphs
    │   ├── theme.ts        light/dark, CSS variable access, reduced motion
    │   └── utils.ts        cn(), clamp()
    ├── components/ui/      primitives: button (key), segmented, pill, led,
    │                       lcd, sonner
    └── components/         Nameplate, OrbitView (+ orbit/scene.ts,
                            orbit/spacecraft.ts, orbit/pointing.ts),
                            AttitudeIcon (+
                            attitude/glyph.ts), OfflineNotice, Controls,
                            ModeLights, PointingGraph, WheelGraph,
                            StatusPills, ThemeToggle
```

## How data flows

`src/lib/sim-store.ts` fetches `/api/config` (retrying every 2 s), then follows
`/api/stream`. The newest frame is the single source of truth. React reads it
through `useSim()`, at most once per animation frame; the orbit scene and the
attitude glyph read it directly in their render loops. If the stream errors or
goes quiet for 4 s the store drops the frame, the console shows "Simulator
offline", and the loop starts again.

Controls post commands to `/api/command` and show the requested value at once
(`useReconciled`); as soon as the stream agrees, or after 1.5 s if it does not,
the value from the stream wins. A refused command shows a toast.

## Theme tokens

All colors are CSS variables in `src/index.css`, defined once per theme:
light on `:root`, dark on `:root[data-theme="dark"]`. `index.html` sets
`data-theme` on `<html>` before first paint (saved choice in `localStorage`
under `shamrock-theme`, otherwise the system setting), and `src/lib/theme.ts`
keeps it current.

- **Surfaces and text are neutral**: white in light mode, near-black in dark
  mode, with pure grays for wells, gauge faces, outline keys, and selector
  tracks.
- **Notre Dame colors are for components**: primary and secondary keys, the
  accent selector thumb, LEDs, gauge ink and fill, graph traces,
  status pills, focus rings, and the 3D view. Light mode has navy primary and
  gold secondary; dark mode flips them.
- The 3D view is dark in both themes; its colors are the `--screen-*`,
  `--axis-*`, `--glyph-*`, and `--beam-*` tokens, which three.js reads at run time and
  again on theme change.
- The `@theme inline` block maps the tokens to Tailwind utilities
  (`text-muted-foreground`, `bg-well`, `font-heading`, and so on).

To change a color, edit the token; do not put raw colors in components.

## Skeuomorphic recipes

Every recipe is a class in the `@layer components` block of `src/index.css`;
the React primitives in `src/components/ui` apply them (with
`class-variance-authority` for variants).

- **Faceplate, no cards.** The page is one continuous surface at full window
  width. Groups are separated by engraved headings (`.engraved`) and grooves
  (`.groove`), never by boxes.
- **Wells** (`.well`): a recessed track, made with an inner top shadow and a
  light bottom lip. Selector tracks, the monogram, and the sub-mode tray sit
  in wells.
- **Keys** (`.key`, `Button`): raised with a top-lit gradient and a drop
  shadow. Pressed (or latched, `data-pressed-in="true"`), a key is pushed in:
  it scales down slightly, the gradient reverses, and the drop shadow becomes
  an inner shadow. Keys never move downward and have no socket ring. The
  scenario keys are two-line keys (`.key-scenario`).
- **Mode lights** (`.mode-light`, `.lamp`): the same key shape, shown pushed in
  while their mode is active, with an LED. They are indicators and take no
  input.
- **Sliding selectors** (`.seg`, `Segmented`): one thumb element moves under
  the active item with a transform and width transition (220 ms,
  `cubic-bezier(.4,0,.2,1)`). `use-sliding-thumb.ts` re-measures it when the
  selection, the layout, or the loaded fonts change.
- **Gauge faces** (`.lcd`, `.graph`): recessed faces, light gray with navy
  ink in light mode and near-black with gold ink in dark mode. The graphs
  are canvases on the same face.
- **Status pills** (`.pill`, `Pill`): solid fill, white bold text, always with
  a word.
- Motion honors `prefers-reduced-motion`, and every control has a visible
  focus ring.

## Licensed fonts

Body text uses Galaxie Polaris and headings use Galaxie Polaris Condensed when
they are available, and fall back to the bundled Libre Franklin and Barlow
Condensed when they are not. To add the licensed files, copy the `.woff2`
files named in `public/fonts/licensed/README.md` into `public/fonts/licensed/`
and reload. That folder is git-ignored apart from its README. While the files
are absent the browser logs a 404 for each face it tries; that is expected and
harmless.

## 3D conventions

- The simulator's inertial frame (ECI, z up) maps to three.js (y up) as
  `(x, y, z) -> (x, z, -y)`. One scene unit is one Earth radius.
- The Earth mesh has Greenwich on +X and is rotated about +Y by
  `earth_angle` (the simulator's ECEF and ECI frames coincide at t = 0).
- Earth lighting: the day texture is also the emissive map (white, about
  0.4), with the sun and ambient lights lowered to match, so the night side
  shows the landmasses and the day side does not wash out. The constants are
  at the top of `src/components/orbit/scene.ts`.
- The spacecraft object uses body axes as its local axes. Each frame its
  orientation is `Q_M * conjugate(q)`, where `q` is the simulator's
  body-from-inertial quaternion (scalar first).
- The spacecraft is drawn enlarged (its longest side is 0.035 Earth radii,
  times the per-camera `model` factor in `MODE_LOOK`: 0.75 in Earth, 0.6 in
  Follow, since the deployed panels more than double its span) so it can be
  seen at orbit scale. Even fully enlarged, the tip of a panel stays well
  above the ground.
- Between stream frames (about 15 a second) the spacecraft is carried
  forward along `v_eci`, and the Earth and station by the Earth's rotation
  rate, for the measured sim rate (`rate_actual`), at most 0.4 s of wall
  time. This keeps the Follow camera smooth; the next frame corrects it.
- The Follow camera sits in the spacecraft's local orbit frame (radial up,
  along-track, cross-track), with radial as the camera's up direction.
- The beams, cones, rays, and the line of sight are built in
  `src/components/orbit/pointing.ts`, in world axes around the spacecraft.
  Rays are traced against the Earth sphere, so a beam aimed at the ground
  ends there. Lines use three's `Line2` so they keep a readable pixel width.
  The lengths per camera are `MODE_LOOK` at the top of `scene.ts`; colors are
  the `--beam-*` tokens.
- The desired-attitude glyph uses the same mapping: the solid body is drawn
  at `Q_M * conjugate(q_target)`, the ghost outline at `Q_M * conjugate(q)`,
  with ECI z up. Its camera is fixed in inertial space on the sun side (it
  re-aims only if the sun direction moves by more than 2°), and the key light
  comes from the sun, so the panels' cell side is in view while sun pointing.
  The glyph is scaled so the whole model, panels included, fits the inset.

The math is in `src/lib/frames.ts`; the scenes are in
`src/components/orbit/scene.ts` and `src/components/attitude/glyph.ts`.

## Swapping in a GLB spacecraft model

The default spacecraft is a box built from `config.spacecraft.dimensions_m`
with a gold comm-patch face, a small sky-blue GPS patch, and the four
deployed solar panels. To use
a real model, save it as `public/models/spacecraft.glb`. The seam is
`loadGlbSpacecraft()` in `src/components/orbit/spacecraft.ts` (marked
`GLB SEAM`): when the file exists it is loaded with `GLTFLoader` and replaces
the box in the orbit view; otherwise the box stays. The desired-attitude
glyph always draws the box with the panels. A GLB model brings its own
panels; only the body axes are added around it.

Author the model in meters, in body axes (+X, +Y, +Z as the simulator defines
them). Many exporters convert to y-up; turn that off, or rotate the model back
inside `loadGlbSpacecraft()`. The model is scaled by the same factor as the
box and keeps the body-axis arrows; the beams and cones are drawn around it
as for the box.
