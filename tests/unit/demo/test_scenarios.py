"""The demo scenarios run through the real executive (slow: about a minute)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.datatypes.command_types import Mode, SubMode  # noqa: E402
from tools.demo.run_demo import DemoLoop, dipole_to_volts, mode_label  # noqa: E402


def run(preset, until):
    loop = DemoLoop(preset=preset)
    frames = []
    while loop.physics.t < until - 0.05 and not loop.stable:
        frames.append(loop.tick())
    return loop, frames


def blocks(frames):
    out = []
    for f in frames:
        label = mode_label(f.mode, f.submode)
        if not out or out[-1] != label:
            out.append(label)
    return out


@pytest.fixture(scope="module")
def normal():
    return run("normal", 5200.0)


@pytest.fixture(scope="module")
def operational():
    return run("operational", 1400.0)


def test_normal_follows_the_mode_sequence(normal):
    loop, frames = normal
    assert blocks(frames)[:3] == ["BOOT", "DETUMBLE", "ORIENT"]
    assert "GROUND POINT" in blocks(frames) and blocks(frames)[-1] == "SUN POINT"
    assert not loop.executive.fault_log
    assert loop.t_end == float("inf")  # the real-world run never resets
    detumble = [f for f in frames if f.mode is Mode.DETUMBLE]
    assert np.degrees(detumble[0].rate_rad_s) > 3.0 and np.degrees(detumble[-1].rate_rad_s) < 0.5


def test_normal_tracks_the_station_during_the_pass(normal):
    _, frames = normal
    ground = [f for f in frames if f.submode is SubMode.GROUND_POINT and f.mode is Mode.OPERATIONAL]
    covered = [f for f in ground if f.station_visible]
    assert covered and not ground[0].station_visible  # the slew starts at the horizon, before the 10 deg mask
    settled = [f for f in covered if f.t > covered[0].t + 30.0]
    assert np.degrees(max(f.patch_station_angle_rad for f in settled)) < 1.5  # includes 0.5 deg attitude noise
    assert np.mean([f.downlink for f in covered]) > 0.95  # the station is inside the 10 deg comm beam


def test_operational_starts_on_the_sun_and_cycles_by_itself(operational):
    loop, frames = operational
    assert frames[0].mode is Mode.OPERATIONAL and np.degrees(frames[0].panel_sun_angle_rad) < 3.0
    # Dump first (momentum is high), then GPS point (the fix is old and the GPS
    # patch shares the sun-facing +Z face, so sun point gives it no sky), then
    # the Notre Dame pass.
    assert blocks(frames)[:6] == ["MOMENTUM DUMP", "SUN POINT", "GPS POINT", "SUN POINT", "GROUND POINT", "SUN POINT"]
    assert not loop.executive.fault_log
    assert frames[0].gps_fix_age_s > 3600.0 and not frames[0].gps_locked
    # The receiver starts cold (minutes to a first fix), so the pass interrupts
    # the first GPS attempt; that is not counted as a failed attempt.
    first_gps = next(i for i, f in enumerate(frames) if f.submode is SubMode.GPS_POINT)
    after = next(f for f in frames[first_gps:] if f.submode is not SubMode.GPS_POINT)
    assert after.mode_reason in ("GPS fix taken", "pausing GPS for the pass")
    limit = loop.config.spacecraft.wheels[0].max_speed
    assert max(np.max(np.abs(f.wheel_speeds)) for f in frames) < 0.8 * limit


def test_detumble_holds_once_stable_then_restarts():
    loop, frames = run("detumble", 8000.0)
    assert loop.stable and loop.last_frame.mode is Mode.DETUMBLE and loop.last_frame.mode_reason == "stable"
    assert {f.mode for f in frames} == {Mode.DETUMBLE}
    frame = loop.advance(40.0)  # past the stable hold: back to launch
    assert frame.t < 40.0 and np.degrees(frame.rate_rad_s) > 2.5  # tumbling again, from launch


def test_dipole_to_volts_keeps_direction_and_respects_limits():
    torquers = DemoLoop().config.spacecraft.torquers
    small = np.array([0.01, -0.02, 0.005])
    per_amp, resistance = torquers[0].dipole_per_amp, torquers[0].resistance
    np.testing.assert_allclose(dipole_to_volts(small, torquers), small / per_amp * resistance)
    big = np.array([10.0, -5.0, 2.0])
    volts = dipole_to_volts(big, torquers)
    assert np.max(np.abs(volts)) == pytest.approx(torquers[0].max_voltage)
    np.testing.assert_allclose(volts / np.linalg.norm(volts), big / np.linalg.norm(big))


def test_unknown_preset_is_rejected():
    with pytest.raises(ValueError):
        DemoLoop(preset="tour")


def test_mode_share_covers_the_rolling_window():
    loop = DemoLoop(preset="operational")
    loop.dt = 0.5
    for _ in range(400):  # 200 s
        loop.step()
    share, span = loop.mode_share(3600.0)
    assert span == pytest.approx(200.0)  # less than a window run: shares of the time so far
    assert sum(share.values()) == pytest.approx(1.0)
    # A 50 s window holds only the latest runs.
    recent, span = loop.mode_share(50.0)
    assert span == pytest.approx(50.0) and sum(recent.values()) == pytest.approx(1.0)
    loop.reset()
    assert loop.mode_share(3600.0) == ({}, 0.0)


def test_step_then_frame_matches_tick():
    a, b = DemoLoop(preset="operational"), DemoLoop(preset="operational")
    for _ in range(30):
        fa = a.tick()
        b.step()
    fb = b.frame()
    assert fa.t == fb.t and (fa.q_true == fb.q_true).all() and fa.mode is fb.mode
    assert b.frame() is fb  # built once per step
