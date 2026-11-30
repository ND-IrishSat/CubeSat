import os
import sys
from pathlib import Path

import numpy as np
import pytest

pygame = pytest.importorskip("pygame")
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from tools.demo import console_ui as ui  # noqa: E402


@pytest.fixture(autouse=True)
def _pygame():
    pygame.font.init()
    yield


def test_palette_uses_notre_dame_values():
    assert ui.ND_BLUE == (12, 35, 64) and ui.ND_GOLD == (174, 145, 66) and ui.ND_GREEN == (10, 132, 61)
    assert ui.LIGHT.primary_bottom == ui.ND_BLUE and ui.DARK.primary_text == ui.ND_BLUE  # dark flips primary to gold


def test_selector_thumb_slides_to_the_clicked_option():
    surf = pygame.Surface((400, 100), pygame.SRCALPHA)
    sel = ui.Selector([("a", "One"), ("b", "Two")], "a")
    sel.draw(surf, (10, 10), ui.LIGHT, 14, False)
    start = sel._x
    target = sel.hit[1][0]
    assert sel.click(target.center) == "b"
    positions = []
    for _ in range(40):
        sel.draw(surf, (10, 10), ui.LIGHT, 14, False)
        positions.append(sel._x)
    assert positions[0] > start and abs(positions[-1] - target.x) < 0.5  # moves, then settles
    assert sel.click((0, 0)) is None


def test_widgets_draw_in_both_themes():
    surf = pygame.Surface((600, 400), pygame.SRCALPHA)
    for theme in (ui.LIGHT, ui.DARK):
        rect = pygame.Rect(20, 20, 160, 50)
        assert ui.raised(surf, rect, 16, theme.key_top, theme.key_bottom, theme).size == rect.size
        assert ui.raised(surf, rect, 16, theme.key_top, theme.key_bottom, theme, pressed=True).w < rect.w  # pushed in
        ui.dial(surf, (300, 120), 70, 3.2, theme)
        ui.dial(surf, (300, 120), 70, None, theme)
        ui.ladder(surf, pygame.Rect(400, 20, 30, 150), 0.4, theme)
        ui.ladder(surf, pygame.Rect(20, 300, 200, 22), -2.0, theme, horizontal=True, alarm=True)
        ui.lcd(surf, pygame.Rect(20, 200, 180, 56), "Error", "1.23°", theme, 18)
        assert ui.pill(surf, (20, 340), "On target", ui.ND_GREEN, 12, light=(120, 255, 160)).w > 0
    assert ui.monogram(40) is not None and ui.monogram(40).get_height() == 40
