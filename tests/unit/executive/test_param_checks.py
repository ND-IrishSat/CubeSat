from dataclasses import fields, replace

from cloversat.config.executive_params import ExecutiveParams
import struct

from cloversat.config.executive_params import WatchdogTaskParams
from cloversat.config.executive_params import RecoveryRung, SubsystemFdirParams
from cloversat.executive.param_checks import (
    watchdog_problems,
    containment_problems,
    POSITIVE_IF_SET,
    REQUIRED,
    UNCHECKED,
    is_positive_number,
    params_checksum,
    validate_params,
)


def test_default_params_are_valid():
    assert validate_params(ExecutiveParams()) == []


def test_every_required_field_missing_is_reported():
    for name in REQUIRED:
        problems = validate_params(replace(ExecutiveParams(), **{name: None}))
        assert any(name in p and "missing" in p for p in problems), name


def test_out_of_range_required_value():
    assert validate_params(replace(ExecutiveParams(), boot_loop_window_s=0.0))
    assert validate_params(replace(ExecutiveParams(), boot_loop_resets=-1))
    assert validate_params(replace(ExecutiveParams(), boot_health_wait_s=float("nan")))
    assert validate_params(replace(ExecutiveParams(), boot_loop_resets=True))


def test_optional_value_unset_is_fine_but_set_must_be_positive():
    assert validate_params(replace(ExecutiveParams(), detumble_rate_threshold=None)) == []
    assert validate_params(replace(ExecutiveParams(), detumble_rate_threshold=-0.1))


def test_checksum_is_stable_for_equal_params():
    assert params_checksum(ExecutiveParams()) == params_checksum(ExecutiveParams())


def test_checksum_catches_a_plausible_value_that_range_checks_miss():
    good, flipped = ExecutiveParams(), replace(ExecutiveParams(), boot_health_wait_s=50.0)
    assert validate_params(flipped) == []          # still "valid"
    assert params_checksum(good) != params_checksum(flipped)


def test_checksum_catches_a_single_bit_flip_in_a_float():
    bits = struct.unpack("<Q", struct.pack("<d", 600.0))[0] ^ 1
    flipped = struct.unpack("<d", struct.pack("<Q", bits))[0]
    assert params_checksum(ExecutiveParams()) != params_checksum(replace(ExecutiveParams(), boot_loop_window_s=flipped))


def test_checksum_covers_nested_watchdog_settings_and_ignores_dict_order():
    a = replace(ExecutiveParams(), watchdog={"gps": WatchdogTaskParams(deadline_s=1.0), "imu": WatchdogTaskParams()})
    b = replace(ExecutiveParams(), watchdog={"imu": WatchdogTaskParams(), "gps": WatchdogTaskParams(deadline_s=1.0)})
    c = replace(a, watchdog={**a.watchdog, "gps": WatchdogTaskParams(deadline_s=2.0)})
    assert params_checksum(a) == params_checksum(b)
    assert params_checksum(a) != params_checksum(c)


def test_checksum_still_computes_for_nan():
    assert isinstance(params_checksum(replace(ExecutiveParams(), boot_health_wait_s=float("nan"))), int)


def test_every_param_field_is_checked_or_explicitly_unchecked():
    names = {f.name for f in fields(ExecutiveParams)}
    groups = [set(REQUIRED), set(POSITIVE_IF_SET), set(UNCHECKED)]
    assert set().union(*groups) == names, f"unaccounted: {names - set().union(*groups)}"
    assert sum(len(g) for g in groups) == len(names), "a field is listed in more than one group"


def test_is_positive_number():
    assert is_positive_number(1) and is_positive_number(0.5)
    for bad in (0, -1, float("nan"), None, "1", True, [], object()):
        assert not is_positive_number(bad), bad


def test_default_containment_params_are_valid():
    assert containment_problems(ExecutiveParams()) == []


def _with(**changes):
    p = ExecutiveParams()
    for key, value in changes.items():
        target, _, field = key.partition("__")
        setattr(p.subsystems[target] if field else p, field or target, value)
    return p


def test_containment_rejects_each_kind_of_bad_subsystem_entry():
    cases = [
        ("vn100__channels", []),
        ("vn100__channels", ["a.b"]),
        ("vn100__channels", ["a", "a"]),
        ("vn100__ladder", []),
        ("vn100__ladder", [RecoveryRung("x", blackout_s=-1.0)]),
        ("vn100__ladder", [RecoveryRung("x", timeout_s=0.0)]),
        ("vn100__ladder", [RecoveryRung("x"), RecoveryRung("x")]),
        ("vn100__detect_ticks", 0),
        ("vn100__frozen_samples", 1),
        ("vn100__stale_after_s", -1.0),
        ("vn100__retry_s", float("nan")),
        ("vn100__actuator", "yes"),
    ]
    for key, value in cases:
        assert containment_problems(_with(**{key: value})), (key, value)


def test_containment_rejects_bad_tables():
    assert containment_problems(_with(blackout_allowance_s={"NOPE": {"*": 1.0}}))
    assert containment_problems(_with(blackout_allowance_s={"SAFE": {"vn100.nope": 1.0}}))
    assert containment_problems(_with(blackout_allowance_s={"SAFE": {"*": -1.0}}))
    for table in (
        {"NOPE": {"a": ["vn100.gyro"]}},
        {"OPERATIONAL": {"a": ["vn100.gyro"]}},             # judged per sub-mode
        {"SAFE": {"a": ["vn100.gyro"]}},
        {"DETUMBLE": {"a": ["vn100.nope"]}},
        {"DETUMBLE": {"a": ["not_a_condition"]}},
        {"DETUMBLE": {}},
        {"DETUMBLE": {"a": []}},
        {"DETUMBLE": [["vn100.gyro"]]},
    ):
        assert containment_problems(_with(capability_requirements=table)), table
    ok = {"DETUMBLE": {"a": ["orbit_valid", "wheels>=1"]}}
    assert containment_problems(_with(capability_requirements=ok)) == []
    assert containment_problems(_with(subsystems={}))
    assert containment_problems(_with(subsystems="x"))


def test_unlimited_allowance_is_valid_but_nan_is_not():
    assert containment_problems(_with(blackout_allowance_s={"SAFE": {"*": float("inf")}})) == []
    assert containment_problems(_with(blackout_allowance_s={"SAFE": {"*": float("nan")}}))


def test_default_watchdog_params_are_valid():
    assert watchdog_problems(ExecutiveParams()) == []


def test_watchdog_table_rules():
    control = WatchdogTaskParams(deadline_s=1.0, stall_after_s=3.0, critical=True)
    for table in (
        None,
        {},
        {"telemetry": control},                                           # control unsupervised
        {"control": replace(control, critical=False)},
        {"control": replace(control, stall_after_s=1.0)},                 # not above deadline
        {"control": replace(control, deadline_s=0.0)},
        {"control": control, "x": "nope"},
    ):
        assert watchdog_problems(replace(ExecutiveParams(), watchdog=table)), table
    assert watchdog_problems(replace(ExecutiveParams(), bus_voltage_key=""))
