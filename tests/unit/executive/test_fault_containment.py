from copy import deepcopy
from dataclasses import replace

import pytest

from cloversat.config.executive_params import ExecutiveParams, RecoveryRung
from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.executive.fault_containment import (
    CHANNEL_STATE_TRANSITIONS,
    DEVICE_STATE_TRANSITIONS,
    SAFE_ACTION,
    is_safe_action,
    ActionResult,
    ChannelMonitor,
    ChannelState as C,
    DeviceState as D,
    FaultContainment,
    Reading,
    mode_key,
    recent_count,
)

SUN = (Mode.OPERATIONAL, SubMode.SUN_POINT)
GROUND = (Mode.OPERATIONAL, SubMode.GROUND_POINT)
GPS = (Mode.OPERATIONAL, SubMode.GPS_POINT)


def params(**sub):
    """Default params with quick timings so tests stay short."""
    p = ExecutiveParams()
    for s in p.subsystems.values():
        s.detect_ticks, s.verify_good_samples, s.settle_s, s.stale_after_s = 2, 2, 3.0, 3.0
        s.frozen_samples, s.retry_s, s.flap_window_s = 5, 100.0, 1000.0
        for k, v in sub.items():
            setattr(s, k, v)
    return p


class Rig:
    """Drives a FaultContainment one second per tick."""

    def __init__(self, p=None, where=SUN):
        self.p = p or params()
        self.fc = FaultContainment(self.p)
        self.t = 0.0
        self.where = where
        self.bad = set()          # qualified channels that return invalid readings
        self.missing = set()      # qualified channels with no reading at all
        self.dark = set()         # qualified channels conditions rule out (eclipse)
        self.conditions = {"orbit_valid"}
        self.requests = []
        self.out = None

    def tick(self, results=(), n=1):
        for _ in range(n):
            readings = {}
            for q in self.fc.channels:
                if q in self.missing:
                    continue
                readings[q] = Reading(
                    t=self.t, valid=q not in self.bad, value=(self.t,), unavailable=q in self.dark
                )
            self.out = self.fc.update(readings, results, *self.where, self.t, self.conditions)
            self.requests += self.out.actions
            self.t += 1.0
        return self.out

    def ok(self, request):
        return ActionResult(request.id, request.subsystem, request.action, True)

    def failed(self, request):
        return ActionResult(request.id, request.subsystem, request.action, False, "x")


# --- tables ---


def test_tables_have_every_state_as_a_key():
    assert set(CHANNEL_STATE_TRANSITIONS) == set(C)
    assert set(DEVICE_STATE_TRANSITIONS) == set(D)


def test_mode_key_and_recent_count():
    assert mode_key(Mode.OPERATIONAL, SubMode.GPS_POINT) == "OPERATIONAL:GPS_POINT"
    assert mode_key(Mode.SAFE, None) == "SAFE"
    assert recent_count([1.0, 50.0, 99.0], 100.0, 60.0) == 2


# --- channel evidence ---


def chan(**kw):
    p = params().subsystems["vn100"]
    for k, v in kw.items():
        setattr(p, k, v)
    return ChannelMonitor("vn100.gyro", p)


def test_one_bad_sample_costs_nothing():
    c = chan()
    c.update(Reading(0.0, valid=False), 0.0)
    assert c.state is C.DETECT
    c.update(Reading(1.0), 1.0)
    assert c.state is C.HEALTHY


def test_detect_ticks_bad_in_a_row_isolates_and_good_samples_restore():
    c = chan()
    for t in (0.0, 1.0):
        c.update(Reading(t, valid=False), t)
    assert c.state is C.ISOLATED and c.isolated_since == 1.0
    c.update(Reading(2.0), 2.0)
    assert c.state is C.ISOLATED          # verify_good_samples = 2
    c.update(Reading(3.0), 3.0)
    assert c.state is C.HEALTHY and c.isolated_since is None


def test_a_bad_sample_resets_the_good_streak():
    c = chan()
    for t in (0.0, 1.0):
        c.update(Reading(t, valid=False), t)
    c.update(Reading(2.0), 2.0)
    c.update(Reading(3.0, valid=False), 3.0)
    c.update(Reading(4.0), 4.0)
    assert c.state is C.ISOLATED


def test_stale_timestamp_and_missing_data_are_bad():
    c = chan()
    c.update(Reading(0.0), 10.0)          # reading is 10 s old, limit 3 s
    assert c.state is C.DETECT
    d = chan()
    d.update(None, 0.0)
    d.update(None, 2.0)
    assert d.state is C.HEALTHY           # not yet stale
    d.update(None, 4.0)
    d.update(None, 5.0)
    assert d.state is C.ISOLATED


@pytest.mark.parametrize("value", [(float("nan"),), (float("inf"), 0.0)])
def test_non_finite_values_are_bad(value):
    c = chan()
    c.update(Reading(0.0, value=value), 0.0)
    assert c.state is C.DETECT


def test_frozen_values_are_bad_but_varying_ones_are_not():
    c = chan()
    for t in range(4):
        c.update(Reading(float(t), value=(1.0, 2.0)), float(t))
    assert c.state is C.HEALTHY
    c.update(Reading(4.0, value=(1.0, 2.0)), 4.0)      # 5th identical
    assert c.state is C.DETECT
    v = chan()
    for t in range(30):
        v.update(Reading(float(t), value=(float(t),)), float(t))
    assert v.state is C.HEALTHY


def test_repeated_reading_with_the_same_timestamp_is_not_new_evidence():
    c = chan()
    for _ in range(10):
        c.update(Reading(0.0, value=(1.0,)), 0.0)
    assert c.state is C.HEALTHY


@pytest.mark.parametrize("kw", [dict(saturated=True, valid=False), dict(blanked=True, valid=False)])
def test_saturated_and_blanked_readings_are_not_evidence(kw):
    c = chan()
    for t in range(10):
        c.update(Reading(float(t), **kw), float(t))
    assert c.state is C.HEALTHY


def test_a_deliberate_blackout_is_not_evidence():
    c = chan()
    for t in range(20):
        c.update(None, float(t), blackout=True)
    assert c.state is C.HEALTHY


# --- device: ladder ---


def isolate_mag(rig):
    rig.bad = {"vn100.mag"}
    rig.tick(n=2)
    assert rig.out.channel_states["vn100.mag"] is C.ISOLATED
    return rig


def test_healthy_system_is_quiet():
    rig = Rig()
    out = rig.tick(n=20)
    assert out.faults == [] and out.actions == [] and not out.capability_lost


def test_device_follows_its_channel_through_detect_to_isolated():
    rig = Rig()
    rig.bad = {"vn100.mag"}
    assert rig.tick().device_states["vn100"] is D.DETECT
    assert rig.tick().device_states["vn100"] is D.ISOLATED


def test_ladder_climbs_one_rung_at_a_time_and_stops_when_verified():
    rig = isolate_mag(Rig())
    out = rig.tick()                                   # observe, no request
    assert out.device_states["vn100"] is D.RECOVERING and rig.requests == []
    rig.tick(n=4)                                      # observe's 3 s pass, nothing fixed
    assert [r.action for r in rig.requests] == ["resync"]
    rig.bad = set()                                    # the resync worked
    rig.tick(results=[rig.ok(rig.requests[0])])
    rig.tick(n=3)
    assert rig.out.device_states["vn100"] is D.HEALTHY
    assert [r.action for r in rig.requests] == ["resync"]   # never reached init


def test_failed_action_goes_straight_to_the_next_rung():
    rig = isolate_mag(Rig())
    rig.tick(n=5)
    resync = rig.requests[-1]
    rig.tick(results=[rig.failed(resync)])
    rig.tick()
    assert rig.requests[-1].action == "init"


def test_hung_action_times_out_and_a_late_answer_is_ignored():
    rig = isolate_mag(Rig())
    rig.tick(n=5)
    resync = rig.requests[-1]
    rig.tick(n=4)                                      # resync timeout is 2 s
    assert rig.requests[-1].action == "init"
    init_started = rig.t - 1
    rig.tick(results=[rig.ok(resync)])                 # the stale answer arrives
    rig.tick(n=5)                                      # a wrongly accepted answer would end init's wait early
    assert rig.requests[-1].action == "init" and rig.t < init_started + 10
    assert rig.out.device_states["vn100"] is D.RECOVERING


def test_ladder_used_up_disables_then_retries_from_the_start():
    rig = isolate_mag(Rig())
    for _ in range(300):
        rig.tick()
        for r in rig.out.actions:
            rig.tick(results=[rig.failed(r)])
        if rig.out.device_states["vn100"] is D.DISABLED:
            break
    assert rig.out.device_states["vn100"] is D.DISABLED and rig.out.disabled == ["vn100"]
    first = len(rig.requests)
    rig.tick(n=50)
    assert len(rig.requests) == first                  # waiting, not hammering
    rig.tick(n=60)                                     # retry_s = 100
    assert rig.requests[first].action == "resync"


def test_disabled_device_that_recovers_by_itself_returns_to_healthy():
    rig = isolate_mag(Rig())
    for _ in range(300):
        rig.tick()
        for r in rig.out.actions:
            rig.tick(results=[rig.failed(r)])
        if rig.out.device_states["vn100"] is D.DISABLED:
            break
    rig.bad = set()
    rig.tick(n=4)
    assert rig.out.device_states["vn100"] is D.HEALTHY


def test_flapping_disables_instead_of_retrying_forever():
    rig = Rig(params(flap_limit=2))
    for _ in range(3):
        rig.bad = {"vn100.mag"}
        rig.tick(n=3)
        if rig.out.device_states["vn100"] is D.DISABLED:
            break
        rig.bad = set()
        rig.tick(n=12)
    assert rig.out.device_states["vn100"] is D.DISABLED


def test_channels_recovering_on_their_own_need_no_action():
    rig = isolate_mag(Rig())
    rig.bad = set()
    rig.tick(n=3)
    assert rig.out.device_states["vn100"] is D.HEALTHY and rig.requests == []


# --- device: blackout gate ---


def run_to_blocking_rung(where):
    """Isolate the mag, then let observe and the free rungs pass."""
    rig = isolate_mag(Rig(where=where))
    rig.tick(n=40)
    return rig


def test_init_runs_in_sun_point_where_a_short_blackout_is_allowed():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=3.0, timeout_s=5.0)]
    rig = isolate_mag(Rig(p, SUN))
    rig.tick(n=2)
    assert [r.action for r in rig.requests] == ["init"]


def test_init_waits_in_ground_point_where_no_blackout_is_allowed():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=3.0, timeout_s=5.0)]
    rig = isolate_mag(Rig(p, GROUND))
    rig.tick(n=100)
    assert rig.requests == [] and rig.out.device_states["vn100"] is D.ISOLATED


def test_gps_point_allows_a_blackout_up_to_its_limit():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=3.0, timeout_s=5.0)]
    rig = isolate_mag(Rig(p, GPS))
    rig.tick(n=2)
    assert [r.action for r in rig.requests] == ["init"]
    p2 = params()
    p2.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=3.5, timeout_s=5.0)]
    rig2 = isolate_mag(Rig(p2, GPS))
    rig2.tick(n=50)
    assert rig2.requests == []


def test_detumble_allows_no_mag_or_gyro_blackout_and_safe_allows_any():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=3.0, timeout_s=5.0)]
    rig = isolate_mag(Rig(p, (Mode.DETUMBLE, None)))
    rig.tick(n=50)
    assert rig.requests == []
    safe = isolate_mag(Rig(p, (Mode.SAFE, None)))
    safe.tick(n=2)
    assert [r.action for r in safe.requests] == ["init"]


def test_unknown_mode_key_allows_nothing():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=0.5, timeout_s=5.0)]
    rig = isolate_mag(Rig(p, (Mode.ORIENT_TRANSITION, None)))
    rig.tick(n=50)
    assert rig.requests == []


def test_blackout_does_not_isolate_the_healthy_channels():
    p = params()
    p.subsystems["vn100"].ladder = [RecoveryRung("init", blackout_s=4.0, timeout_s=8.0)]
    rig = isolate_mag(Rig(p, SUN))
    rig.missing = {"vn100.gyro", "vn100.mag", "vn100.accel"}    # the device is down
    rig.tick(n=2)
    init = rig.requests[0]
    rig.tick(n=3)
    assert rig.out.channel_states["vn100.gyro"] is C.HEALTHY
    rig.missing, rig.bad = set(), set()
    rig.tick(results=[rig.ok(init)])
    rig.tick(n=10)
    assert rig.out.device_states["vn100"] is D.HEALTHY


# --- actuators ---


def test_isolating_an_actuator_requests_safe_and_an_unconfirmed_one_is_flagged():
    rig = Rig()
    rig.bad = {"wheels.yaw"}
    rig.tick(n=2)
    safe = [r for r in rig.requests if is_safe_action(r.action)]
    assert [r.subsystem for r in safe] == ["wheels"]
    rig.tick(results=[rig.failed(safe[0])])
    assert rig.out.isolation_unconfirmed
    rig.tick(results=[rig.ok(safe[0])])
    assert not rig.out.isolation_unconfirmed


def test_sensors_are_not_told_to_safe():
    rig = isolate_mag(Rig())
    assert not any(is_safe_action(r.action) for r in rig.requests)


# --- capability ---


def lose(rig, *channels):
    rig.bad = set(channels)
    rig.tick(n=3)
    return rig.out


def test_operational_survives_losing_the_mag_or_the_gyro_but_not_wheels():
    assert not lose(Rig(), "vn100.mag").capability_lost
    assert not lose(Rig(), "vn100.gyro").capability_lost        # mag + sun stand in
    assert lose(Rig(), "wheels.roll", "wheels.pitch").capability_lost


def submodes(rig):
    return rig.out.available_submodes


def test_everything_healthy_makes_every_submode_available_on_its_first_choice():
    rig = Rig()
    rig.tick()
    assert submodes(rig) == {
        "SUN_POINT": "sensor_gyro",
        "GPS_POINT": "gyro",
        "GROUND_POINT": "gyro",
        "MOMENTUM_DUMP": "hold_gyro",
    }


def test_gyro_loss_keeps_sun_point_and_dumping_and_blocks_the_gyro_submodes():
    rig = Rig()
    out = lose(rig, "vn100.gyro")
    assert not out.capability_lost
    assert submodes(rig) == {"SUN_POINT": "sensor_mag", "MOMENTUM_DUMP": "hold_sun"}
    rig.bad = set()
    rig.tick(n=4)
    assert len(submodes(rig)) == 4


def test_sun_sensor_loss_points_by_ephemeris():
    rig = Rig()
    assert not lose(rig, "sun_sensor.all").capability_lost
    assert submodes(rig)["SUN_POINT"] == "ephemeris"


def test_ephemeris_needs_the_orbit():
    rig = Rig()
    rig.conditions = set()
    out = lose(rig, "sun_sensor.all")
    assert out.capability_lost and "SUN_POINT" not in submodes(rig)


def test_no_orbit_blocks_ground_pointing_but_not_gps_pointing():
    rig = Rig()
    rig.conditions = set()
    out = rig.tick()
    assert "GROUND_POINT" not in submodes(rig) and "GPS_POINT" in submodes(rig)
    assert not out.capability_lost


def test_momentum_dump_without_any_attitude_source_is_still_available():
    rig = Rig()
    lose(rig, "vn100.gyro", "sun_sensor.all")
    assert submodes(rig) == {"MOMENTUM_DUMP": "no_hold"}


@pytest.mark.parametrize("lost", ["vn100.mag", "torquers.x"])
def test_momentum_dump_needs_the_mag_and_torquers_and_losing_it_is_not_fatal(lost):
    rig = Rig()
    out = lose(rig, lost)
    assert "MOMENTUM_DUMP" not in submodes(rig) and not out.capability_lost


def test_the_current_submode_does_not_change_what_forces_safe():
    rig = Rig(where=GPS)
    assert not lose(rig, "vn100.gyro").capability_lost      # GPS_POINT blocked, home fine
    assert "GPS_POINT" not in submodes(rig)


def test_a_submode_with_no_requirement_is_available():
    p = params()
    p.capability_requirements = {}
    rig = Rig(p)
    rig.tick()
    assert submodes(rig) == {s.name: "" for s in SubMode}


@pytest.mark.parametrize("pair", [("vn100.gyro", "vn100.mag"), ("vn100.gyro", "sun_sensor.all")])
def test_sun_point_needs_the_sun_sensor_or_both_gyro_and_mag(pair):
    assert lose(Rig(), *pair).capability_lost


@pytest.mark.parametrize("mode", [Mode.ORIENT_TRANSITION, Mode.OPERATIONAL])
def test_eclipse_takes_the_fallback_away_without_faulting_the_sun_sensor(mode):
    rig = Rig(where=(mode, None))
    lose(rig, "vn100.gyro")
    assert not rig.out.capability_lost
    rig.dark = {"sun_sensor.all"}
    out = rig.tick(n=20)
    assert out.capability_lost and "SUN_POINT" not in out.available_submodes
    assert out.channel_states["sun_sensor.all"] is C.HEALTHY
    assert out.device_states["sun_sensor"] is D.HEALTHY
    rig.dark = set()                                            # sunrise
    assert not rig.tick().capability_lost


def test_eclipse_alone_just_moves_sun_point_to_the_ephemeris():
    rig = Rig()
    rig.dark = {"sun_sensor.all"}
    out = rig.tick(n=50)
    assert not out.capability_lost and out.faults == []
    assert out.available_submodes["SUN_POINT"] == "ephemeris"


def test_a_blanked_channel_still_counts_toward_capability():
    c = chan()
    c.update(Reading(0.0, blanked=True), 0.0)
    assert c.available
    c.update(Reading(1.0, unavailable=True), 1.0)
    assert not c.available and c.state is C.HEALTHY
    c.update(Reading(2.0), 2.0)
    assert c.available


def test_no_rung_is_spent_while_the_broken_sensor_cannot_be_verified():
    rig = Rig(where=GROUND)
    rig.bad = {"sun_sensor.all"}
    rig.tick(n=2)
    rig.bad, rig.dark = set(), {"sun_sensor.all"}
    rig.where = SUN
    rig.tick(n=int(rig.p.max_degraded_s) + 50)
    assert rig.requests == [] and rig.out.device_states["sun_sensor"] is D.ISOLATED
    assert not rig.out.degraded_too_long
    rig.bad, rig.dark = {"sun_sensor.all"}, set()               # sunrise, still broken
    rig.tick(n=6)
    assert [r.action for r in rig.requests] == ["init"]


def test_a_rung_waits_for_sunrise_before_it_is_judged_a_failure():
    p = params()
    p.subsystems["sun_sensor"].ladder = [RecoveryRung("init", blackout_s=1.0, timeout_s=5.0)]
    rig = Rig(p)
    rig.bad = {"sun_sensor.all"}
    rig.tick(n=3)
    init = rig.requests[-1]
    rig.bad, rig.dark = set(), {"sun_sensor.all"}
    rig.tick(results=[rig.ok(init)])
    rig.tick(n=60)
    assert rig.out.device_states["sun_sensor"] is D.RECOVERING
    rig.dark = set()
    rig.tick(n=6)
    assert rig.out.device_states["sun_sensor"] is D.HEALTHY


def test_detumble_has_only_the_torquer_path():
    where = (Mode.DETUMBLE, None)
    assert lose(Rig(where=where), "vn100.mag").capability_lost
    assert lose(Rig(where=where), "torquers.x").capability_lost
    assert not lose(Rig(where=where), "vn100.gyro", "wheels.roll", "wheels.pitch").capability_lost


def test_safe_and_boot_are_judged_by_what_detumble_needs():
    for mode in (Mode.SAFE, Mode.BOOT):
        assert lose(Rig(where=(mode, None)), "vn100.mag").capability_lost
        assert not lose(Rig(where=(mode, None)), "vn100.gyro", "wheels.roll", "wheels.pitch").capability_lost


def test_a_mode_with_no_requirement_is_never_capability_lost():
    p = params()
    p.capability_requirements = {}
    assert not lose(Rig(p), "vn100.gyro", "vn100.mag", "wheels.roll", "wheels.pitch").capability_lost


# --- degraded too long, common cause ---


def test_needed_channel_isolated_too_long_flags_a_planned_excursion():
    rig = Rig(where=GROUND)                            # recovery is not allowed here
    p = rig.p
    isolate_mag(rig)
    rig.tick(n=int(p.max_degraded_s) - 10)
    assert not rig.out.degraded_too_long
    rig.tick(n=20)
    assert rig.out.degraded_too_long


def test_unneeded_channel_never_forces_an_excursion():
    rig = Rig(where=GROUND)
    rig.bad = {"vn100.accel"}
    rig.tick(n=int(rig.p.max_degraded_s) + 20)
    assert not rig.out.degraded_too_long


def test_disabled_device_no_longer_counts_as_degrading():
    rig = Rig(where=GROUND)
    p = rig.p
    p.subsystems["vn100"].retry_s = 1e9
    rig.fc = FaultContainment(p)
    isolate_mag(rig)
    rig.fc.devices["vn100"].state = D.DISABLED
    rig.tick(n=int(p.max_degraded_s) + 20)
    assert not rig.out.degraded_too_long


def test_two_devices_failing_together_is_a_common_cause():
    assert lose(Rig(), "vn100.mag", "torquers.x").common_cause
    assert not lose(Rig(), "vn100.mag").common_cause


def test_devices_failing_far_apart_are_not_a_common_cause():
    rig = Rig()
    rig.bad = {"vn100.mag"}
    rig.tick(n=3)
    rig.tick(n=100)
    rig.bad = {"vn100.mag", "torquers.x"}
    out = rig.tick(n=3)
    assert not out.common_cause


# --- construction ---


def test_from_params_refuses_unusable_params():
    assert FaultContainment.from_params(ExecutiveParams()) is not None
    for bad in (dict(subsystems={}), dict(subsystems="x"), dict(max_degraded_s=None),
                dict(blackout_allowance_s={"NOPE": {}}), dict(capability_requirements={"DETUMBLE": {"a": ["x.y"]}})):
        assert FaultContainment.from_params(replace(ExecutiveParams(), **bad)) is None, bad


def test_containment_keeps_working_from_its_own_copy_of_the_params():
    p = params()
    fc = FaultContainment(p)
    p.subsystems.clear()                                # corrupted afterwards
    out = fc.update({}, [], *SUN, 0.0)
    assert "vn100" in out.device_states


# --- unconfirmed safing ---


def startup_failure(name="wheels"):
    return ActionResult(0, name, SAFE_ACTION, False, "timeout")


def test_a_failed_startup_safe_is_flagged_and_retried_until_it_succeeds():
    rig = Rig()                                         # safe_retry_s = 5
    rig.tick(results=[startup_failure()])
    assert rig.out.isolation_unconfirmed
    rig.tick(n=4)
    assert rig.requests == []                           # not due yet
    rig.tick()
    (retry,) = rig.requests
    assert (retry.subsystem, retry.action) == ("wheels", SAFE_ACTION) and retry.id > 0
    rig.tick(results=[rig.failed(retry)])
    rig.tick(n=6)
    assert len(rig.requests) == 2 and rig.out.isolation_unconfirmed
    rig.tick(results=[rig.ok(rig.requests[-1])])
    rig.tick(n=20)
    assert not rig.out.isolation_unconfirmed and len(rig.requests) == 2


def test_an_actuator_with_no_containment_entry_is_still_tracked():
    rig = Rig()
    rig.tick(results=[startup_failure("deployable")])
    rig.tick(n=6)
    assert rig.out.isolation_unconfirmed and rig.requests[-1].subsystem == "deployable"


def test_a_successful_startup_safe_flags_nothing():
    rig = Rig()
    rig.tick(results=[ActionResult(0, "wheels", SAFE_ACTION, True)])
    assert not rig.out.isolation_unconfirmed


def test_healthy_data_does_not_clear_an_unconfirmed_safe():
    rig = Rig()
    rig.tick(results=[startup_failure()])
    rig.tick(n=3)                                       # wheels read healthy throughout
    assert rig.out.device_states["wheels"] is D.HEALTHY and rig.out.isolation_unconfirmed


# --- per-axis actuators ---


def test_one_lost_wheel_is_survivable_and_two_are_not():
    one = lose(Rig(), "wheels.pitch")
    assert not one.capability_lost and one.sun_seek_capable and not one.operational_lost
    two = lose(Rig(), "wheels.pitch", "wheels.skew")
    assert two.capability_lost and two.operational_lost and not two.sun_seek_capable


def test_only_the_lost_axis_is_told_to_safe_and_each_only_once():
    rig = Rig()
    lose(rig, "wheels.yaw")
    rig.tick(n=20)
    assert [r.action for r in rig.requests if is_safe_action(r.action)] == ["safe:yaw"]
    lose(rig, "wheels.yaw", "wheels.roll")                     # a second one, later
    assert [r.action for r in rig.requests if is_safe_action(r.action)] == ["safe:yaw", "safe:roll"]


def test_an_axis_that_recovers_and_fails_again_is_told_again():
    rig = Rig(params(flap_limit=10))
    lose(rig, "torquers.y")
    rig.bad = set()
    rig.tick(n=4)
    lose(rig, "torquers.y")
    assert [r.action for r in rig.requests if is_safe_action(r.action)] == ["safe:y", "safe:y"]


def test_a_single_channel_actuator_uses_plain_safe():
    p = params()
    p.subsystems["torquers"].channels = ["all"]
    p.capability_requirements = {}
    p.blackout_allowance_s = {}
    rig = Rig(p)
    lose(rig, "torquers.all")
    assert [r.action for r in rig.requests if is_safe_action(r.action)] == [SAFE_ACTION]


def test_axis_failures_are_tracked_separately_and_whole_safe_clears_them():
    rig = Rig()
    fail = lambda a: ActionResult(0, "wheels", a, False)
    rig.tick(results=[fail("safe:roll"), fail("safe:pitch")])
    rig.tick(results=[ActionResult(0, "wheels", "safe:roll", True)])
    assert rig.out.isolation_unconfirmed
    rig.tick(n=6)
    assert {r.action for r in rig.requests} == {"safe:pitch"}
    rig.tick(results=[ActionResult(0, "wheels", SAFE_ACTION, True)])
    assert not rig.out.isolation_unconfirmed


def test_wheel_board_recovery_waits_for_safe():
    rig = Rig()
    lose(rig, "wheels.roll")
    rig.tick(n=60)
    assert not any(r.action == "init" for r in rig.requests)
    rig.where = (Mode.SAFE, None)
    rig.tick(n=3)
    assert any(r.action == "init" and r.subsystem == "wheels" for r in rig.requests)


@pytest.mark.parametrize("item", ["wheels>=0", "wheels>=5", "wheels>=x", "nope>=1", "wheels>="])
def test_bad_count_requirements_are_rejected(item):
    p = params()
    p.capability_requirements = {"DETUMBLE": {"a": [item]}}
    assert FaultContainment.from_params(p) is None
