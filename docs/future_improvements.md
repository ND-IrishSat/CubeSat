# Future improvements

Known gaps and agreed next steps, most important first. Each item says what is
wrong today, why it matters, and what a fix needs. Move an item to
`open_questions.md` if it turns into a decision the team has to make.

## High priority

### End ground point once the downlink is done

**Today:** OPERATIONAL stays in GROUND_POINT for the whole pass and returns to
SUN_POINT only when the station drops below the horizon
(`executive/operational_mode.py`, `select_submode`). Nothing knows whether
there is anything left to send.

**Why it matters:** a pass lasts up to about 8 minutes. If the queue is empty
after two, the rest of the pass is spent off the sun (less power) and holding
the comm patch on the station (wheel effort) for nothing.

**What a fix needs:**

- A downlink queue the executive can see: bytes or frames waiting, and how
  much went out during this pass (from `executive/telemetry.py`, OQ-9 record
  format).
- A rule in `select_submode`: leave GROUND_POINT when the queue is empty, or
  after the planned frames have been sent at least N times.
- **No uplink (OQ-8):** the ground cannot acknowledge anything, so "done" can
  only mean "everything queued has been transmitted", not "received". Decide
  whether each frame is sent once or repeated across passes, and whether a
  minimum time on the station is kept for margin.
- A test: a short queue ends ground point early; a long queue holds it to the
  end of the pass; a pass that starts during a dump still works.

### Eclipse behavior (needs a design decision first)

**Today:** SUN_POINT keeps tracking the predicted sun through eclipse, spending
wheel effort while the panel produces nothing.

**How the satellite can know it is in eclipse** (pick one or combine):

- **Predict:** orbit estimate + sun almanac -> cylindrical or conical shadow
  test, plus the next entry/exit times (`estimation/eclipse_model.py`:
  `in_eclipse`, `next_transitions`; still stubs). Works with no sensors, but
  depends on the orbit estimate being current (GPS fix age).
- **Measure:** solar panel currents (`HealthInterface.read_panel_currents`)
  and sun sensor intensity drop to near zero. Direct, but a panel pointed away
  from the sun also reads near zero, so it cannot tell "eclipse" from "not
  facing the sun" alone.
- **Combine (recommended):** predict the window, confirm with the measurement,
  and add margin for the penumbra (a few seconds at 500 km).

**What to do in eclipse (decision needed):**

- Hold the last attitude (cheapest), or pre-point to where the sun will rise
  so the panel is charging at eclipse exit (best for power, needs the exit
  time), or use the time for something else (momentum dump, GPS point).
- Ground passes can happen in eclipse; GROUND_POINT should still preempt.
- How eclipse interacts with SAFE and low power (FDIR).

**How often it matters:** depends on the sun angle to the orbit plane (beta).
For the demo's 500 km, 51.6 deg orbit: 0% of an orbit at beta -71 deg (the
Operational preset), 20% at -62 deg (Normal), about 32-36% at low beta.

### Cancel the dump torque on the wheels

**Today:** `control/controller.py` sends the momentum-dump dipole but not the
matching `dump_wheel_torque` that `momentum_dump_law.py` says the wheels need,
so the PD loop absorbs it as an attitude error.

**What a fix needs:** add `dump_wheel_torque(m_applied, B_body)` to the wheel
command while dumping, using the dipole the coils are actually producing.

### Model GPS visibility from the real constellation

**Today:** the GPS receiver locks whenever zenith is inside the patch's 45 deg
cone (placeholder), after 30 s. With the GPS patch on +Z (the same face the
deployed panels point at the sun), sun point gives it sky only when the sun is
high above the local horizon, so the fix goes stale and GPS POINT runs about
once an hour. Earlier, with the panels on a side face, the GPS patch sat near
zenith and GPS POINT almost never ran: visibility depends strongly on mounting
and season (sun angle to the orbit plane).

**Better model:** propagate the GPS constellation (31 satellites in 6 planes at
about 20,200 km, 55 deg inclination), count the satellites that are inside the
patch's cone and not blocked by Earth, and require at least 4 for a fix. Two
sources:

- **Nominal constellation** from the published reference slots (no download):
  realistic geometry, not today's exact sky.
- **Real ephemeris** from current GPS TLEs (CelesTrak) with the `sgp4`
  package already in the project: the real sky for the sim date, but it needs
  a downloaded file kept in the repo.

## Medium priority

- **Use the deployed inertia in the physics.** The demo body inertia is a
  uniform 3 kg 2U box (stowed). Four deployed panels roughly double the span
  and raise the X/Y inertia; detumble time, slew rates and gains all depend on
  it. Needs panel mass and hinge geometry from mechanical.
- **Confirm the mounting.** Placeholders in `config/demo_profile.py`: comm
  patch -Z; deployed panels and GPS patch +Z; sun sensors on +-Z and two side
  faces (+X used as the roll reference). Roll rules are in
  `control/roll_reference.py` (side sun sensor to the sun in ground and GPS
  point, to the orbit normal in sun point).

- **Reconcile the PD sign convention.** `state-management` uses
  `error_quaternion(q, q_target)` with `+Kp`; the demo branch uses
  `error_quaternion(q_target, q)` with `-Kp`. Same torque; pick one before the
  branches merge.
- **Decide who builds pointing targets.** `Controller` expects
  `ModeCommand.target`; today the demo loop attaches it. `control/target_builder.py`
  on `state-management` was written for this.
- **Confirm antenna patterns.** The comm (10 deg half-beamwidth) and GPS
  (45 deg) cones are placeholders (`config/demo_profile.py`).
