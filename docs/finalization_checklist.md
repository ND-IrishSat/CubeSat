# Finalization checklist

Everything that must be true before the flight code is declared final. Add to
it whenever a shortcut, placeholder or "later" is introduced, with the reason.
Tick an item only when it is done and a test or a command proves it.

## Params

- [ ] **Type verification.** `validate_params` rejects non-numbers only in the
      fields it lists. Check every field against its declared type: int vs
      float, `bool` rejected where a number is meant, `Optional` fields either
      `None` or the right type, and the nested `watchdog` and `FdirLimits`
      entries. Derive the check from the dataclass annotations so a new field
      can't be missed.
- [ ] Cross-field rules, not just ranges (so far: `low_power_exit_v` above
      `low_power_enter_v`). Look for others: SAFE dwell vs hold, boot-loop
      resets vs window, detumble hold vs control period.
- [ ] Every `ExecutiveParams` field is in `REQUIRED`, `POSITIVE_IF_SET` or
      `UNCHECKED` with a reason (a test enforces this). Empty `UNCHECKED`
      except for fields that are deliberately free-form.
- [ ] Each mode's params go into `REQUIRED` when that mode is built, so a
      missing value is PARAMS_INVALID at boot and not a crash cycle.
- [ ] Add new fields and new nested param types to the fuzz test
      (`test_fallback_robustness.py`) so the fallback path stays safe on them.
- [ ] Replace every placeholder value (see below) with a justified number.

## Placeholders to replace

- [ ] `FdirLimits`: `low_power_enter_v`, `low_power_exit_v` (needs the battery, HW).
- [ ] `safe_min_dwell_s`, `safe_clear_hold_s` (OQ-7).
- [ ] `safe_wheel_momentum_limit`, `safe_slew_rate`, `safe_gain_scale`
      (SAFE sun-seek).
- [ ] `boot_loop_resets`, `boot_loop_window_s`, `boot_health_wait_s`.
- [ ] The `watchdog` task table, `health_read_timeout_s`, `health_stale_after_s`.
- [ ] `handler_fault_reset_ticks`, `handler_fault_log_size`.
- [ ] Detumble, pointing and rate thresholds (OQ-4), deploy limits.

## No stubs left

- [ ] `grep -rn "NotImplementedError" cloversat` finds nothing.
- [ ] SAFE sun-seek is built, and the `except NotImplementedError` in
      `test_fallback_robustness.py` is removed.
- [ ] Every `[BLOCKED]` and `TODO(...)` tag is resolved or consciously accepted.
- [ ] Decide whether SAFE catches a sun-seek failure itself and falls back to
      PASSIVE, so only the trivial passive path can fault.

## Fallback path (FDIR, SAFE, reset check, state manager)

- [ ] None of it raises on a corrupt param (the fuzz test covers this).
- [ ] `main.py` stops kicking the hardware watchdog when
      `FdirFlags.reset_requested` is set or `executive_reset_required(...)`
      is True. Both are tested as functions; the wiring is not built.
- [ ] `main.py` wraps the stages after `StateManager` (controller, allocation,
      scheduler, drivers) so an exception there is attributed to a subsystem
      and not left to kill the loop.
- [ ] Fault containment is built (`fault_containment.py`, `recovery_executor.py`)
      but not wired: `main.py` must build `Reading`s from each device's
      `Sample`, pass them to `FdirChecks.evaluate(observations=...)`, hand
      `flags.actions` to the executor, `poll` it, and pass the results back next
      tick. Until `observations` is given, containment is skipped.
- [ ] Drivers implement `recovery_actions()` (`safe`, `resync`, `init`, `reset`),
      and something owns the `power_cycle` switch if the hardware has one.
      The VN-100's vendored library has `reset()`.
- [ ] Mode exit criteria never decide on stale data. Each handler's exit
      checks require valid, fresh inputs (`rates_valid`, `attitude_valid`), and
      any hold timer resets (or pauses) when the data lapses. Otherwise a gyro
      frozen at a low value can complete a "rates low for N seconds" timer
      while blind. Applies to:
      - [ ] DETUMBLE (rates below threshold for the hold time)
      - [ ] ORIENT_TRANSITION (attitude acquired, rates high -> back to DETUMBLE)
      - [ ] OPERATIONAL (on-target checks and sub-mode changes)
      Add a test per handler: freeze the input and confirm no exit fires.
- [ ] Blackout hold: whenever the estimate is invalid (a planned blackout or
      a sensor that died), the controller commands zero torque (wheel speed
      constant, torquers off) and the estimator coasts on its last rate. Needs
      an "invalid estimate" path in `control/` and `estimation/` (OQ-1).
- [ ] Later, not required: slew-limit the first seconds after a blackout
      (reuse `control/slew_limiter.py`), and derive the blackout allowances from
      the filter covariance and `pointing_error_tolerance` instead of fixed
      seconds.
- [ ] The torquer firing schedule publishes `Reading.blanked` for the mag, so a
      mag disturbed by our own torquers is not counted as faulty.
- [ ] Saturation (a gyro clipping while tumbling) is reported as
      `Reading.saturated`, never as invalid.
- [ ] Replace the placeholder tables in `ExecutiveParams`: the ladders and
      their blackout and timeout values, `blackout_allowance_s`,
      `capability_requirements`, `max_degraded_s`, and the per-subsystem thresholds.
- [ ] DETUMBLE's allowances are static and conservative (no mag or gyro
      blackout). A recovery of a device the active detumble path doesn't use
      could be allowed; make that dynamic if it matters.
- [ ] The OPERATIONAL handler extends GPS_POINT after a blackout so the GPS
      still gets a fix and coordinates.
- [ ] Flight devices have channel names that match `ExecutiveParams.subsystems`
      (the defaults assume `vn100`, `wheels`, `torquers`).
- [ ] Plausible-but-wrong data (a flipped axis, a bias jump) is not detected;
      needs cross-checks or estimator residuals attributed to a sensor.
- [ ] The hardware watchdog timeout is known and tested on the real board.

## Wiring not yet done

- [ ] `FdirChecks.set_boot_context` is called after BOOT's RECORD_RESET step,
      with the right `wall_offset` (RTC time minus the clock given to `evaluate`).
- [ ] `FdirChecks.evaluate` is passed the mode that was active this tick.
- [ ] `disabled_subsystems`: seed from and save to `PersistedState`, together
      with the watchdog's retry design. Decide how long a disabled subsystem
      stays disabled across reboots.
- [ ] `main.py` implemented. Its heartbeat task, each period: `collect`,
      `FdirChecks.evaluate`, then `kick_if_healthy(t, reset_requested=
      flags.reset_requested or executive_reset_required(...))`.
- [ ] Every supervised task calls `check_in` once per loop iteration, after its
      work (control, telemetry, slow_io). Check `unknown_check_ins` is empty.
- [ ] All times given to the supervisor, heartbeat, FDIR and `Sample.t` come
      from the same monotonic clock.
- [ ] `watchdog_driver.py` implemented; the hardware timeout is longer than the
      heartbeat period plus `health_read_timeout_s` per read, with margin. The
      watchdog is armed early enough in boot to catch a hang there, and BOOT
      (which blocks on storage and the RTC) can't outlast it.
- [ ] A health driver implements `HealthInterface`; `bus_voltage_key` and
      `bus_current_key` match its rail names (HW).
- [ ] Worker threads in `heartbeat.py` and `recovery_executor.py` are not
      daemon threads, so a hung driver call would block a clean shutdown. A
      watchdog reset covers flight; decide for commanded shutdown.
- [ ] A stalled non-critical task is only reported. Decide whether any should be
      restarted, and whether `slow_io` (it does the persistence writes) should
      be critical.
- [ ] A dead health sensor leaves bus voltage unknown, so low power can't be
      detected. Decide whether prolonged unknown voltage should force SAFE.
- [ ] `storage_driver.py`: atomic write of each copy (persistence relies on it).

## Known gaps and decisions

- [ ] `deployed` is not trustworthy when `state_trusted` is False: deployment
      must re-read the sensor before any burn.
- [ ] A dead RTC means no reset is recorded, so a boot loop goes undetected.
- [ ] A boot loop does not say which subsystem caused it, so none is disabled.
- [ ] FDIR checks not built: sensor freshness, rate spikes. Estimator check has
      no debounce (one invalid tick in OPERATIONAL forces SAFE).
- [ ] A mode that crashes every time it is entered cycles through SAFE about
      every 2 minutes and never resets. Decide whether that is acceptable, or
      add a held HANDLER_FAULT reason, a reset after repeated faults, or a
      degraded fallback (magnetometer-only B-dot in SAFE).
- [ ] SAFE comms and downlink-dependent features (OQ-7, OQ-8, OQ-9).

## Tests and docs

- [ ] Integration tests cover each SAFE reason end to end (low power,
      estimator, subsystem, critical fault, boot loop, params).
- [ ] `docs/state_flow.md` matches the code (the sync test passes), and a
      mutation check confirmed it fails when a diagram or table is changed.
- [ ] Hardware-in-the-loop run of boot, reset and watchdog behavior.
- [ ] American spelling everywhere; docstrings match behavior.

## Reset behavior and the I2C boards

- [ ] `main.py` brings up buses, then calls `safe_actuators` (deployable,
      wheels, torquers) before anything else, and passes the results to the
      first `FdirChecks.evaluate`. The executor knows each of those names and
      each offers a `safe` recovery action.
- [ ] `I2CBus.recover()` is implemented and runs at startup before safing: a
      reset mid-transfer can leave a board holding SDA low, and nothing on that
      bus works until SCL is clocked or the board loses power.
- [ ] Every I2C and GPIO call has a timeout, so a stuck bus can't hang the
      control loop (which would reset us, again and again).
- [ ] Hardware: what each board does while the computer resets. A PWM expander
      keeps its last output. Prefer a board-side command timeout or an
      output-enable line that a reset pulls to "off".
- [ ] Hardware: GPIO lines (direction, enable, burn) have pull resistors to
      their safe level, since they are undriven during a reset.
- [ ] Hardware: can any board be power-cycled by the computer? A computer reset
      does not power-cycle them. This decides whether `power_cycle` exists.
- [ ] Every `init()` rewrites the board's full configuration; none assumes
      power-on defaults.
- [ ] Containment treats a stuck bus as one cause. Add a bus-level recovery
      (`I2CBus.recover`) rather than only per-device rungs.
- [ ] Test on hardware: reset during an I2C write, and during a torquer firing.
- [ ] `startup_safe_timeout_s`, `startup_safe_attempts`, `safe_retry_s`
      justified, and the worst case fits inside the watchdog timeout if armed.

## Sensor alternatives

- [ ] The estimator can run without the gyro (OQ-1), reporting `rates_valid` and
      `attitude_valid` honestly. If it can't, remove the gyro-less alternatives (`sensor_mag`,
      `sun_sensor`, `hold_sun`).
- [ ] `main.py` marks the sun sensor reading `unavailable` in eclipse (from the
      estimate's `in_eclipse`, or the sensor itself).
- [ ] The OPERATIONAL handler picks only from `flags.available_submodes` (None
      means unknown), returns to SUN_POINT when the current sub-mode drops out,
      and follows the named alternative.
- [ ] Ephemeris pointing: sun direction from time and orbit. The estimator keeps
      attitude from gyro + mag and reports `attitude_valid` and `orbit_valid`
      honestly. Nothing checks that the clock is right.
- [ ] MOMENTUM_DUMP wiring (the law is built, `momentum_dump_law`):
  - [ ] The controller adds `dump_wheel_torque` to the attitude torque, or uses
        it alone when there is no attitude.
  - [ ] It gets the dipole the coils are producing at that instant: after
        allocation limits, zero outside the scheduler's ACTUATE window. The
        wheels and the scheduler must be synchronized.
  - [ ] Torquer allocation limits a dipole by scaling all axes together.
  - [ ] The OPERATIONAL handler holds `DumpState` via `next_dump_state`, and
        bounds how long a dump with no attitude hold may run (coil error turns
        into body rate).
  - [ ] Set `dump_gain`, `dump_h_start`, `dump_h_stop` (OQ-4).
- [ ] Wheel torque sign: `wheel_torque_body` is on the body; motor torque is the
      negative. Handle it once, in allocation or the wheel loop, and test it.
- [ ] SAFE is held while OPERATIONAL is impossible and rates are known low. With
      rates unknown it exits to DETUMBLE, which must stay there until it can
      confirm them. Test this once DETUMBLE exists. `safe_hold_max_rate` must be
      at or below the DETUMBLE exit threshold.
- [ ] The VN-100 carries both gyro and mag, so a whole-device failure takes the
      fallback with it, and recovering it blacks out the fallback's mag.
- [ ] A sun sensor driver, its channel names, ladder and placeholder values (HW).

## Per-axis actuators

- [ ] Control allocation excludes axes whose `flags.channel_states` is
      `ISOLATED`, and handles 3 of 4 wheels (the wheel geometry must let any
      three span all axes).
- [ ] The wheel and torquer drivers offer `safe`, `safe:<axis>` (`roll`/`pitch`/`yaw`/`skew`,
      `x`/`y`/`z`) and `init`. A wheel's safe coasts; check that "command 0"
      is not a brake under the OQ-3 interface.
- [ ] `main.py` maps driver axis indices to those channel names.
- [ ] Wheel and torquer readings omit `value` when steady is normal, and a
      command-versus-response check decides `valid`.
- [ ] Confirm the wheel layout with hardware: three on the body axes plus one
      skewed (assumed), or a pyramid.
- [ ] Decide whether DETUMBLE can accept 2 of 3 torquers once control can fly it.

## Sensor needs

- [ ] The table in `cloversat/executive/README.md` and `capability_requirements`
      agree on the gyro and SUN_POINT's sun sensor. The config also requires
      wheels, mag and torquers, which the table doesn't list; add them to it.
