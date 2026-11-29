import sys
from pathlib import Path

import numpy as np
import pytest

# tools/ is not an installed package; make the repo root importable for this test.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.datatypes.command_types import SubMode  # noqa: E402
from tools.demo.run_demo import (  # noqa: E402
    MAX_SMOOTH_WARP,
    T_END_S,
    T_START_S,
    DemoLoop,
    Frame,
    warp_for_duration,
)

ONE_DEG = np.radians(1.0)


@pytest.fixture(scope="module")
def frames() -> list[Frame]:
    """One full demo segment (about 5 s to run)."""
    loop = DemoLoop()
    out = []
    while loop.physics.t < T_END_S:
        out.append(loop.tick())
    return out


def _ground_block(frames: list[Frame]) -> list[Frame]:
    return [f for f in frames if f.submode is SubMode.GROUND_POINT]


def test_warp_fits_segment_into_duration() -> None:
    assert np.isclose(warp_for_duration(70.0), (T_END_S - T_START_S) / 70.0)
    assert np.isclose(warp_for_duration(150.0) * 150.0, T_END_S - T_START_S)


def test_warp_warns_when_too_fast() -> None:
    short = (T_END_S - T_START_S) / (2.0 * MAX_SMOOTH_WARP)
    with pytest.warns(UserWarning):
        warp_for_duration(short)


def test_warp_rejects_non_positive_duration() -> None:
    with pytest.raises(ValueError):
        warp_for_duration(0.0)


def test_acquires_the_sun_from_a_random_start(frames: list[Frame]) -> None:
    assert frames[0].panel_sun_angle_rad > np.radians(30.0)  # it really starts off-target
    acquired = [f.t for f in frames if f.panel_sun_angle_rad < ONE_DEG]
    assert acquired and acquired[0] < T_START_S + 60.0


def test_sun_point_holds_panel_on_sun(frames: list[Frame]) -> None:
    before_pass = [f for f in frames if f.submode is SubMode.SUN_POINT and 300.0 <= f.t <= 365.0]
    after_pass = [f for f in frames if f.submode is SubMode.SUN_POINT and f.t >= 880.0]

    for f in before_pass + after_pass:
        assert f.panel_sun_angle_rad < ONE_DEG


def test_one_ground_pass_while_station_visible(frames: list[Frame]) -> None:
    ground = _ground_block(frames)
    times = np.array([f.t for f in ground])

    assert 360.0 < times[0] < 380.0
    assert 820.0 < times[-1] < 840.0
    assert np.allclose(np.diff(times), 0.1)  # one contiguous block
    # Mode follows visibility (GPS noise can flip a tick or two at the edges).
    mismatches = sum((f.submode is SubMode.GROUND_POINT) != f.station_visible for f in frames)
    assert mismatches <= 5


def test_ground_point_tracks_station(frames: list[Frame]) -> None:
    ground = _ground_block(frames)
    settled = [f for f in ground if f.t >= ground[0].t + 30.0]

    for f in settled:
        assert f.patch_station_angle_rad < ONE_DEG


def test_wheels_stay_under_limit(frames: list[Frame]) -> None:
    max_speed = DemoLoop().config.spacecraft.wheels[0].max_speed
    for f in frames:
        assert np.all(np.abs(f.wheel_speeds) < max_speed)


def test_reset_replays_the_same_run() -> None:
    a, b = DemoLoop(), DemoLoop()
    for _ in range(50):
        fa, fb = a.tick(), b.tick()
    assert np.allclose(fa.q_true, fb.q_true)

    a.reset()
    for _ in range(50):
        fa = a.tick()
    assert np.allclose(fa.q_true, fb.q_true)


def test_advance_restarts_at_end_of_segment() -> None:
    loop = DemoLoop(t_start=T_START_S, t_end=T_START_S + 5.0)

    loop.advance(5.0)
    frame = loop.advance(1.0)

    assert frame.t < T_START_S + 2.0
