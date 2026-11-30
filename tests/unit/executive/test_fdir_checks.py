from dataclasses import replace
from types import SimpleNamespace

import pytest

from cloversat.config.executive_params import ExecutiveParams, FdirLimits
from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.datatypes.health_types import HealthReport, TaskHealth
from cloversat.datatypes.state_types import PersistedState
from cloversat.executive.fault_containment import ActionResult, Reading
from cloversat.executive.fdir_checks import (
    POWER_STATE_TRANSITIONS,
    FdirChecks,
    PowerState,
    SafeReason,
)
from cloversat.executive.param_checks import params_checksum, validate_params

H = TaskHealth
P = ExecutiveParams()
ENTER, EXIT = P.fdir_limits.low_power_enter_v, P.fdir_limits.low_power_exit_v
GOOD_V = (ENTER + EXIT) / 2 + 1.0  # above the exit threshold


def health(v=GOOD_V, **tasks):
    return HealthReport(t=0.0, bus_voltage=v, tasks=tasks)


def est(attitude=True, rates=True):
    return SimpleNamespace(attitude_valid=attitude, rates_valid=rates)


def run(fdir, h=None, e=None, mode=Mode.DETUMBLE, t=0.0):
    return fdir.evaluate(h or health(), e or est(), t, mode)


# --- valid and the force_safe invariant ---


def test_flags_are_valid_after_first_evaluation():
    assert run(FdirChecks(P)).valid is True


def test_clean_tick_has_no_reasons():
    f = run(FdirChecks(P))
    assert f.safe_reasons == set() and f.force_safe is False and f.faults == []


@pytest.mark.parametrize("h", [health(ENTER - 0.1), health(control=H.STALLED)])
def test_force_safe_is_true_exactly_when_there_are_reasons(h):
    f = run(FdirChecks(P), h)
    assert f.safe_reasons and f.force_safe is True


# --- low power ---


def test_power_table():
    assert POWER_STATE_TRANSITIONS == {
        PowerState.NORMAL: {PowerState.LOW},
        PowerState.LOW: {PowerState.NORMAL},
    }


def test_below_enter_threshold_is_low_power():
    f = run(FdirChecks(P), health(ENTER - 0.01))
    assert f.low_power and f.safe_reasons == {SafeReason.LOW_POWER}


def test_exactly_at_enter_threshold_is_not_yet_low():
    assert not run(FdirChecks(P), health(ENTER)).low_power


def test_between_thresholds_holds_the_state_both_ways():
    mid = (ENTER + EXIT) / 2
    fdir = FdirChecks(P)
    assert not run(fdir, health(mid)).low_power           # came from NORMAL
    run(fdir, health(ENTER - 0.1))
    assert run(fdir, health(mid)).low_power               # came from LOW


def test_low_power_leaves_only_above_exit_threshold():
    fdir = FdirChecks(P)
    run(fdir, health(ENTER - 0.1))
    assert run(fdir, health(EXIT)).low_power
    f = run(fdir, health(EXIT + 0.01))
    assert not f.low_power and fdir.power_state is PowerState.NORMAL and f.safe_reasons == set()


def test_voltage_hovering_near_one_threshold_does_not_chatter():
    fdir = FdirChecks(P)
    states = [run(fdir, health(v)).low_power for v in (ENTER - 0.05, ENTER + 0.05, ENTER - 0.05, ENTER + 0.05)]
    assert states == [True, True, True, True]


@pytest.mark.parametrize("v", [float("nan"), float("inf"), None])
def test_unreadable_voltage_is_a_fault_and_holds_state(v):
    fdir = FdirChecks(P)
    f = run(fdir, health(v))
    assert "bus_voltage_invalid" in f.faults and not f.low_power
    run(fdir, health(ENTER - 0.1))
    assert run(fdir, health(v)).low_power  # still low: no guessing


# --- estimator ---


@pytest.mark.parametrize("bad", [est(attitude=False), est(rates=False)])
def test_operational_invalid_estimate_raises_reason(bad):
    f = run(FdirChecks(P), e=bad, mode=Mode.OPERATIONAL)
    assert f.safe_reasons == {SafeReason.ESTIMATOR_INVALID} and "estimator_invalid" in f.faults


def test_safe_invalid_estimate_is_a_fault_only_never_a_held_reason():
    f = run(FdirChecks(P), e=est(attitude=False), mode=Mode.SAFE)
    assert f.safe_reasons == set() and "estimator_invalid" in f.faults


@pytest.mark.parametrize("mode", [Mode.BOOT, Mode.DETUMBLE, Mode.ORIENT_TRANSITION])
def test_estimator_not_checked_in_other_modes(mode):
    f = run(FdirChecks(P), e=est(attitude=False, rates=False), mode=mode)
    assert f.safe_reasons == set() and f.faults == []


# --- tasks and health read errors ---


def test_late_task_is_a_fault_only():
    f = run(FdirChecks(P), health(control=H.LATE))
    assert f.faults == ["late:control"] and f.safe_reasons == set()


def test_stalled_non_critical_task_is_a_fault_only():
    f = run(FdirChecks(P), health(telemetry=H.STALLED))
    assert f.faults == ["stalled:telemetry"] and f.safe_reasons == set()


def test_stalled_critical_task_raises_critical_fault_until_it_returns():
    fdir = FdirChecks(P)
    assert run(fdir, health(control=H.STALLED)).safe_reasons == {SafeReason.CRITICAL_FAULT}
    assert run(fdir, health(control=H.ON_TIME)).safe_reasons == set()


def test_stalled_task_without_a_watchdog_entry_is_treated_as_critical():
    f = run(FdirChecks(P), health(mystery=H.STALLED))
    assert f.safe_reasons == {SafeReason.CRITICAL_FAULT}


def test_health_read_errors_become_fault_entries():
    h = health()
    h.errors = ["health:power: stale"]
    f = run(FdirChecks(P), h)
    assert f.faults == ["health:power: stale"] and f.safe_reasons == set()


# --- params ---


def test_invalid_params_raise_reason_and_name_the_problem():
    bad = replace(P, heartbeat_period_s=None)
    f = run(FdirChecks(bad))
    assert f.safe_reasons == {SafeReason.PARAMS_INVALID}
    assert any("heartbeat_period_s" in x for x in f.faults)


def test_inverted_power_thresholds_are_invalid():
    bad = replace(P, fdir_limits=FdirLimits(low_power_enter_v=3.7, low_power_exit_v=3.4))
    assert any("low_power_exit_v" in p for p in validate_params(bad))


def test_checksum_change_after_boot_raises_params_invalid():
    params = replace(P)
    fdir = FdirChecks(params)
    fdir.set_boot_context(PersistedState(), params_checksum(params), 0.0)
    assert run(fdir).safe_reasons == set()
    params.boot_loop_window_s = 6000.0   # valid but not what BOOT saw
    f = run(fdir)
    assert f.safe_reasons == {SafeReason.PARAMS_INVALID} and "params_changed" in f.faults


def test_checksum_change_requests_a_reset_but_invalid_at_boot_does_not():
    params = replace(P)
    fdir = FdirChecks(params)
    fdir.set_boot_context(PersistedState(), params_checksum(params), 0.0)
    assert run(fdir).reset_requested is False
    params.boot_loop_window_s = 6000.0
    assert run(fdir).reset_requested is True

    bad = replace(P, heartbeat_period_s=None)           # wrong from the start
    fdir = FdirChecks(bad)
    fdir.set_boot_context(PersistedState(), params_checksum(bad), 0.0)
    f = run(fdir)
    assert f.safe_reasons == {SafeReason.PARAMS_INVALID} and f.reset_requested is False


def test_no_checksum_baseline_means_no_change_check():
    params = replace(P)
    fdir = FdirChecks(params)
    params.boot_loop_window_s = 6000.0
    assert run(fdir).safe_reasons == set()


# --- boot loop ---


def booted(resets, offset=0.0, params=P):
    fdir = FdirChecks(params)
    fdir.set_boot_context(PersistedState(recent_reset_times=resets), params_checksum(params), offset)
    return fdir


def test_boot_loop_raises_reason():
    fdir = booted([900.0, 950.0, 1000.0])
    assert run(fdir, t=1010.0).safe_reasons == {SafeReason.BOOT_LOOP}


def test_boot_loop_clears_as_the_window_slides():
    fdir = booted([900.0, 950.0, 1000.0])
    assert SafeReason.BOOT_LOOP in run(fdir, t=1010.0).safe_reasons
    assert SafeReason.BOOT_LOOP in run(fdir, t=900.0 + P.boot_loop_window_s).safe_reasons  # oldest still in
    assert run(fdir, t=900.0 + P.boot_loop_window_s + 1).safe_reasons == set()               # 2 left: below 3


def test_wall_offset_converts_the_evaluate_clock_to_rtc():
    # evaluate() clock starts at 0 at boot; the RTC read 1000 then.
    fdir = booted([900.0, 950.0, 1000.0], offset=1000.0)
    assert SafeReason.BOOT_LOOP in run(fdir, t=5.0).safe_reasons
    assert run(fdir, t=P.boot_loop_window_s + 500.0).safe_reasons == set()


def test_boot_loop_skipped_when_rtc_unavailable_or_no_context():
    assert run(booted([900.0, 950.0, 1000.0], offset=None), t=1010.0).safe_reasons == set()
    assert run(FdirChecks(P), t=1010.0).safe_reasons == set()


def test_reasons_combine():
    f = run(booted([900.0, 950.0, 1000.0]), health(ENTER - 0.1, control=H.STALLED), mode=Mode.OPERATIONAL, t=1010.0,
            e=est(attitude=False))
    assert f.safe_reasons == {
        SafeReason.LOW_POWER,
        SafeReason.CRITICAL_FAULT,
        SafeReason.ESTIMATOR_INVALID,
        SafeReason.BOOT_LOOP,
    }


# --- fault containment through FDIR ---

CHANNELS = list(FdirChecks(ExecutiveParams())._containment.channels)
TWO_WHEELS = {"wheels.roll", "wheels.pitch"}


def obs(t, bad=()):
    return {q: Reading(t=t, valid=q not in bad, value=(t,)) for q in CHANNELS}


def contain(fdir, ticks, bad=(), mode=Mode.OPERATIONAL, params_t0=0.0):
    f = None
    for i in range(ticks):
        t = params_t0 + i
        f = fdir.evaluate(health(), est(), t, mode, SubMode.SUN_POINT, obs(t, bad))
    return f


def test_containment_is_skipped_unless_observations_are_given():
    f = run(FdirChecks(P), e=est())
    assert f.device_states == {} and f.actions == [] and f.channel_states == {}


def test_healthy_observations_raise_nothing_and_report_states():
    f = contain(FdirChecks(P), 10)
    assert f.safe_reasons == set() and f.faults == ["unavailable:GROUND_POINT"]  # no orbit in est()
    assert f.device_states["vn100"] == "HEALTHY" and f.channel_states["vn100.mag"] == "HEALTHY"


def test_losing_a_channel_the_mode_can_live_without_raises_nothing():
    f = contain(FdirChecks(P), 6, bad={"vn100.mag"})
    assert f.channel_states["vn100.mag"] == "ISOLATED" and f.safe_reasons == set()
    assert "channel:vn100.mag:isolated" in f.faults


def test_losing_a_needed_channel_raises_subsystem_recovery():
    f = contain(FdirChecks(P), 6, bad=TWO_WHEELS)
    assert f.safe_reasons == {SafeReason.SUBSYSTEM_RECOVERY} and "capability_lost" in f.faults


def test_losing_the_gyro_blocks_submodes_without_a_safe_reason():
    f = contain(FdirChecks(P), 6, bad={"vn100.gyro"})
    assert f.safe_reasons == set()
    assert f.available_submodes == {"SUN_POINT": "sensor_mag", "MOMENTUM_DUMP": "hold_sun"}
    assert "unavailable:GPS_POINT" in f.faults


def test_orbit_validity_comes_from_the_estimate():
    fdir = FdirChecks(P)
    e = SimpleNamespace(attitude_valid=True, rates_valid=True, orbit_valid=True)
    f = fdir.evaluate(health(), e, 0.0, Mode.OPERATIONAL, SubMode.SUN_POINT, obs(0.0))
    assert "GROUND_POINT" in f.available_submodes
    e.orbit_valid = False
    f = fdir.evaluate(health(), e, 1.0, Mode.OPERATIONAL, SubMode.SUN_POINT, obs(1.0))
    assert "GROUND_POINT" not in f.available_submodes


def test_submodes_are_unknown_not_empty_without_containment():
    assert run(FdirChecks(P)).available_submodes is None


def test_invalid_estimate_during_a_momentum_dump_is_only_logged():
    fdir = FdirChecks(P)
    bad = est(attitude=False, rates=False)
    f = fdir.evaluate(health(), bad, 0.0, Mode.OPERATIONAL, SubMode.MOMENTUM_DUMP)
    assert f.safe_reasons == set() and "estimator_invalid" in f.faults
    f = fdir.evaluate(health(), bad, 1.0, Mode.OPERATIONAL, SubMode.SUN_POINT)
    assert f.safe_reasons == {SafeReason.ESTIMATOR_INVALID}


def test_two_devices_failing_together_raise_critical_fault():
    f = contain(FdirChecks(P), 6, bad={"vn100.mag", "torquers.x"})
    assert SafeReason.CRITICAL_FAULT in f.safe_reasons and "common_cause" in f.faults


def test_an_unconfirmed_safe_raises_critical_fault():
    fdir = FdirChecks(P)
    request = None
    for i in range(6):
        out = fdir.evaluate(health(), est(), float(i), Mode.SAFE, None, obs(float(i), {"torquers.x"}))
        request = request or next((a for a in out.actions if a.action == "safe:x"), None)
    assert request is not None
    out = fdir.evaluate(health(), est(), 7.0, Mode.SAFE, None, obs(7.0, {"torquers.x"}),
                        [ActionResult(request.id, "torquers", request.action, False)])
    assert SafeReason.CRITICAL_FAULT in out.safe_reasons and "isolation_unconfirmed" in out.faults


def test_flags_carry_the_requested_actions():
    fdir = FdirChecks(P)
    seen = []
    for i in range(30):
        f = fdir.evaluate(health(), est(), float(i), Mode.SAFE, None, obs(float(i), {"vn100.mag"}))
        seen += [a.action for a in f.actions]
    assert "resync" in seen


def test_unusable_containment_params_are_a_fault_not_a_crash():
    bad = replace(P, subsystems={})
    f = FdirChecks(bad).evaluate(health(), est(), 0.0, Mode.SAFE, None, {})
    assert "containment_unavailable" in f.faults
