import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pygame")
pytest.importorskip("OpenGL")
pytest.importorskip("pyquaternion")

# tools/ is not an installed package; make the repo root importable for this test.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from cloversat.datatypes.command_types import Mode, SubMode  # noqa: E402
from cloversat.geometry.quaternion import from_rotation_matrix  # noqa: E402
from tools.analysis.visualizer import rotate_points_by_quaternion  # noqa: E402
from tools.demo.display import (  # noqa: E402
    WHEEL_BAR_RPM,
    body_to_view,
    hud_lines,
    parse_size,
    wheel_bar,
)
from tools.demo.run_demo import DemoLoop  # noqa: E402

RPM = 2.0 * np.pi / 60.0
MAX_SPEED = 5310.0 * RPM


def test_body_axis_is_drawn_where_it_points() -> None:
    # Body turned +90 deg about z: its +x axis points along inertial +y.
    rz90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    q = from_rotation_matrix(rz90.T)  # inertial -> body

    drawn = rotate_points_by_quaternion(np.array([[1.0, 0.0, 0.0]]), body_to_view(q))[0]

    assert np.allclose(drawn, [0.0, 1.0, 0.0], atol=1e-9)


def test_wheel_bar_fill_and_colour() -> None:
    assert wheel_bar(0.0, MAX_SPEED)[0] == 0.0
    assert np.isclose(wheel_bar(0.5 * WHEEL_BAR_RPM * RPM, MAX_SPEED)[0], 0.5)
    assert np.isclose(wheel_bar(-2.0 * WHEEL_BAR_RPM * RPM, MAX_SPEED)[0], -1.0)  # clipped
    assert wheel_bar(0.1 * MAX_SPEED, MAX_SPEED)[1] == (80, 210, 110)  # green
    assert wheel_bar(0.6 * MAX_SPEED, MAX_SPEED)[1] == (235, 200, 60)  # yellow
    assert wheel_bar(0.9 * MAX_SPEED, MAX_SPEED)[1] == (235, 70, 60)  # red


def test_hud_lines_follow_the_mode() -> None:
    loop = DemoLoop()
    frame = loop.tick()
    frame.mode = Mode.OPERATIONAL  # the first tick is detumble now that modes switch on their own
    frame.submode = SubMode.SUN_POINT

    sun_lines = hud_lines(frame, 10.7, loop.t_start)
    frame.submode = SubMode.GROUND_POINT
    ground_lines = hud_lines(frame, 10.7, loop.t_start)

    assert "SUN POINT" in sun_lines[1] and "panel" in sun_lines[3]
    assert "GROUND POINT" in ground_lines[1] and "patch" in ground_lines[3]
    assert "10.7x" in sun_lines[-1] and "T+00:00" in sun_lines[-1]


def test_status_says_turning_or_on_target() -> None:
    frame = DemoLoop().tick()  # starts tumbled, far from the target
    frame.mode = Mode.OPERATIONAL  # the first tick is detumble (no target) now that modes switch on their own
    frame.submode = SubMode.SUN_POINT
    frame.pointing_error_rad = np.radians(90.0)

    assert "TURNING TO TARGET" in hud_lines(frame, 10.7, 0.0)[2]
    frame.pointing_error_rad = np.radians(1.0)
    assert "ON TARGET" in hud_lines(frame, 10.7, 0.0)[2]


def test_parse_size() -> None:
    assert parse_size("1920x1080") == (1920, 1080)
    for bad in ("1920", "axb", "0x720"):
        with pytest.raises(ValueError):
            parse_size(bad)
