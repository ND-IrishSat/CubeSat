"""Banquet demo: the console drawn around the 3D view.

Purpose:  Draw the 2D console for ``display.DemoDisplay`` onto a pygame
          surface: nameplate, mode lights, pointing dial, wheel and torquer
          gauges, telemetry readouts, controls and status pills.
Inputs:   A ``run_demo.Frame``, the display state (theme, preset, speed,
          paused), the rectangle the 3D view occupies.
Outputs:  An RGBA surface the size of the window. The 3D view's rectangle is
          left transparent so the OpenGL scene shows through.
Status:   [NEW] demo-only, not flight code
Port from: none

Look: a modern skeuomorphic flight console. One continuous faceplate across
the whole window (no cards, no page margins), neutral white or near-black,
with Notre Dame blue and gold only on components. Keys are raised and look
pushed in when active; selectors have a thumb that slides; gauges are LED
ladders in squared slots; readouts sit in recessed wells. The 3D view is dark
in both themes.

Fonts: licensed Galaxie Polaris files dropped into ``tools/demo/fonts/`` are
used first (see the README there); otherwise system fonts that are close.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Optional

import numpy as np
import pygame

Color = tuple[int, int, int]

ASSETS = Path(__file__).resolve().parent / "assets"
FONT_DIR = Path(__file__).resolve().parent / "fonts"

# ---- Notre Dame palette (onmessage.nd.edu/university-branding/colors) ----
ND_BLUE: Color = (12, 35, 64)
ND_BLUE_MEDIUM: Color = (20, 56, 101)
ND_BLUE_BRIGHT: Color = (28, 79, 143)
ND_BLUE_DEEP: Color = (8, 22, 41)
ND_GOLD: Color = (174, 145, 66)
ND_GOLD_DARK: Color = (140, 117, 53)
ND_GOLD_BRIGHT: Color = (211, 159, 16)
ND_GOLD_LIGHT: Color = (194, 165, 86)
ND_GREEN: Color = (10, 132, 61)
DESTRUCTIVE: Color = (200, 16, 46)
ACCENT_BLUE: Color = (61, 127, 217)
ACCENT_TEAL: Color = (18, 147, 140)
ACCENT_ORANGE: Color = (213, 94, 0)
ACCENT_GRAY: Color = (124, 135, 152)
SPACE: Color = (4, 7, 14)
"""The 3D view's background, the same in both themes."""


@dataclass(frozen=True)
class Theme:
    """Neutral surfaces for one theme; brand colors are shared constants."""

    name: str
    page_top: Color
    page_bottom: Color
    well: Color
    well_shadow: int  # alpha of the recess shadow
    text: Color
    muted: Color
    key_top: Color
    key_bottom: Color
    key_text: Color
    face_top: Color
    face_bottom: Color
    ink: Color  # gauge fill and readout digits
    ink_dim: Color
    tick: Color
    primary_top: Color
    primary_bottom: Color
    primary_text: Color
    secondary_top: Color
    secondary_bottom: Color
    secondary_text: Color
    shadow: int  # alpha of drop shadows
    highlight: int  # alpha of the top-edge highlight


LIGHT = Theme(
    name="light",
    page_top=(255, 255, 255),
    page_bottom=(242, 242, 244),
    well=(230, 230, 233),
    well_shadow=70,
    text=(17, 17, 19),
    muted=(92, 92, 100),
    key_top=(255, 255, 255),
    key_bottom=(232, 232, 236),
    key_text=(17, 17, 19),
    face_top=(244, 244, 246),
    face_bottom=(220, 220, 225),
    ink=ND_BLUE,
    ink_dim=(92, 92, 100),
    tick=ND_BLUE,
    primary_top=ND_BLUE_MEDIUM,
    primary_bottom=ND_BLUE,
    primary_text=(248, 244, 236),
    secondary_top=ND_GOLD_LIGHT,
    secondary_bottom=ND_GOLD_DARK,
    secondary_text=ND_BLUE,
    shadow=60,
    highlight=230,
)

DARK = Theme(
    name="dark",
    page_top=(20, 20, 22),
    page_bottom=(8, 8, 9),
    well=(0, 0, 0),
    well_shadow=200,
    text=(245, 245, 245),
    muted=(161, 161, 168),
    key_top=(30, 30, 33),
    key_bottom=(14, 14, 15),
    key_text=(245, 245, 245),
    face_top=(26, 26, 28),
    face_bottom=(6, 6, 7),
    ink=ND_GOLD_BRIGHT,
    ink_dim=ND_GOLD_DARK,
    tick=(212, 212, 216),
    primary_top=ND_GOLD_LIGHT,
    primary_bottom=ND_GOLD_DARK,
    primary_text=ND_BLUE,
    secondary_top=ND_BLUE_BRIGHT,
    secondary_bottom=ND_BLUE_MEDIUM,
    secondary_text=(248, 244, 236),
    shadow=170,
    highlight=40,
)

THEMES = {"light": LIGHT, "dark": DARK}


# ---- Fonts ---------------------------------------------------------------

_HEADING_FONTS = ["avenirnextcondensed", "dincondensed", "arialnarrow", "arial"]
_BODY_FONTS = ["helveticaneue", "avenirnext", "arial"]
_MONO_FONTS = ["sfmono", "menlo", "monaco", "couriernew"]


def _licensed(prefix: str) -> Optional[str]:
    """Path of a licensed font file in ``tools/demo/fonts`` starting with ``prefix``."""
    if not FONT_DIR.is_dir():
        return None
    for path in sorted(FONT_DIR.iterdir()):
        if path.name.lower().startswith(prefix.lower()) and path.suffix.lower() in (".ttf", ".otf"):
            return str(path)
    return None


@lru_cache(maxsize=None)
def font(role: str, size: int, bold: bool = False) -> pygame.font.Font:
    """A font for ``role`` ("heading", "body" or "mono") at ``size`` pixels."""
    licensed = {
        "heading": _licensed("GalaxiePolarisCondensed"),
        "body": _licensed("GalaxiePolaris-Bold" if bold else "GalaxiePolaris-Book"),
    }.get(role)
    if licensed:
        return pygame.font.Font(licensed, size)
    names = {"heading": _HEADING_FONTS, "body": _BODY_FONTS, "mono": _MONO_FONTS}[role]
    path = next((pygame.font.match_font(name, bold=bold) for name in names if pygame.font.match_font(name)), None)
    face = pygame.font.Font(path, size)
    face.set_bold(bold and path is not None and not pygame.font.match_font(names[0], bold=True))
    return face


# ---- Primitives ------------------------------------------------------------

def mix(a: Color, b: Color, t: float) -> Color:
    """Blend two colors; ``t`` = 0 gives ``a``."""
    return tuple(int(round(x + (y - x) * t)) for x, y in zip(a, b))  # type: ignore[return-value]


@lru_cache(maxsize=512)
def _rounded_gradient(w: int, h: int, radius: int, top: Color, bottom: Color) -> pygame.Surface:
    """A vertical gradient clipped to a rounded rectangle."""
    w, h = max(w, 1), max(h, 1)
    grad = pygame.Surface((1, h), pygame.SRCALPHA)
    for y in range(h):
        grad.set_at((0, y), mix(top, bottom, y / max(h - 1, 1)) + (255,))
    grad = pygame.transform.scale(grad, (w, h))
    mask = pygame.Surface((w, h), pygame.SRCALPHA)
    pygame.draw.rect(mask, (255, 255, 255, 255), (0, 0, w, h), border_radius=radius)
    grad.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
    return grad


@lru_cache(maxsize=256)
def _soft_shadow(w: int, h: int, radius: int, alpha: int, blur: int) -> pygame.Surface:
    """A blurred rounded-rectangle shadow, ``blur`` pixels wider on each side."""
    pad = blur * 2
    base = pygame.Surface((w + 2 * pad, h + 2 * pad), pygame.SRCALPHA)
    pygame.draw.rect(base, (0, 0, 0, alpha), (pad, pad, w, h), border_radius=radius)
    small = max(1, blur // 2)
    shrunk = pygame.transform.smoothscale(base, (max(1, base.get_width() // small), max(1, base.get_height() // small)))
    return pygame.transform.smoothscale(shrunk, base.get_size())


def shadow(surf: pygame.Surface, rect: pygame.Rect, radius: int, alpha: int, blur: int = 8, dy: int = 5) -> None:
    """Drop shadow under ``rect``."""
    sh = _soft_shadow(rect.w, rect.h, radius, alpha, blur)
    pad = blur * 2
    surf.blit(sh, (rect.x - pad, rect.y - pad + dy))


def raised(surf: pygame.Surface, rect: pygame.Rect, radius: int, top: Color, bottom: Color, theme: Theme,
           pressed: bool = False) -> pygame.Rect:
    """A raised key face. ``pressed`` sinks it: smaller, lighting reversed,
    inner shadow, no drop shadow. Returns the face rectangle actually drawn."""
    if pressed:
        face = rect.inflate(-max(2, rect.w // 28), -max(2, rect.h // 14))
        surf.blit(_rounded_gradient(face.w, face.h, radius, mix(bottom, (0, 0, 0), 0.06), top), face.topleft)
        _inner_shadow(surf, face, radius, theme.well_shadow + 20)
        return face
    shadow(surf, rect, radius, theme.shadow, blur=7, dy=5)
    surf.blit(_rounded_gradient(rect.w, rect.h, radius, top, bottom), rect.topleft)
    _top_highlight(surf, rect, radius, theme.highlight)
    return rect


def well(surf: pygame.Surface, rect: pygame.Rect, radius: int, theme: Theme, top: Optional[Color] = None,
         bottom: Optional[Color] = None) -> None:
    """A recess in the faceplate."""
    surf.blit(_rounded_gradient(rect.w, rect.h, radius, top or theme.well, bottom or theme.well), rect.topleft)
    _inner_shadow(surf, rect, radius, theme.well_shadow)


@lru_cache(maxsize=256)
def _inner_shadow_surf(w: int, h: int, radius: int, alpha: int) -> pygame.Surface:
    out = pygame.Surface((w, h), pygame.SRCALPHA)
    depth = max(3, min(10, h // 4))
    for i in range(depth):
        a = int(alpha * (1 - i / depth) ** 2)
        pygame.draw.rect(out, (0, 0, 0, a), (0, i, w, h - i), width=1, border_top_left_radius=radius,
                         border_top_right_radius=radius, border_bottom_left_radius=radius,
                         border_bottom_right_radius=radius)
    mask = pygame.Surface((w, h), pygame.SRCALPHA)
    pygame.draw.rect(mask, (255, 255, 255, 255), (0, 0, w, h), border_radius=radius)
    out.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
    return out


def _inner_shadow(surf: pygame.Surface, rect: pygame.Rect, radius: int, alpha: int) -> None:
    surf.blit(_inner_shadow_surf(rect.w, rect.h, radius, min(alpha, 255)), rect.topleft)


def _top_highlight(surf: pygame.Surface, rect: pygame.Rect, radius: int, alpha: int) -> None:
    line = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
    pygame.draw.rect(line, (255, 255, 255, alpha), (0, 0, rect.w, rect.h), width=1, border_radius=radius)
    cut = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
    pygame.draw.rect(cut, (255, 255, 255, 255), (0, 0, rect.w, max(2, rect.h // 3)))
    line.blit(cut, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
    surf.blit(line, rect.topleft)


def text(surf: pygame.Surface, pos: tuple[int, int], value: str, face: pygame.font.Font, color: Color,
         anchor: str = "topleft", tracking: int = 0) -> pygame.Rect:
    """Draw text; ``tracking`` adds pixels between letters (for engraved labels)."""
    if tracking:
        glyphs = [face.render(ch, True, color) for ch in value]
        width = sum(g.get_width() for g in glyphs) + tracking * max(len(glyphs) - 1, 0)
        img = pygame.Surface((max(width, 1), face.get_height()), pygame.SRCALPHA)
        x = 0
        for g in glyphs:
            img.blit(g, (x, 0))
            x += g.get_width() + tracking
    else:
        img = face.render(value, True, color)
    rect = img.get_rect(**{anchor: pos})
    surf.blit(img, rect)
    return rect


def label(surf: pygame.Surface, pos: tuple[int, int], value: str, theme: Theme, size: int) -> pygame.Rect:
    """Engraved uppercase section label."""
    return text(surf, pos, value.upper(), font("heading", size, bold=True), theme.muted, tracking=max(1, size // 7))


def led(surf: pygame.Surface, center: tuple[int, int], radius: int, color: Optional[Color]) -> None:
    """An LED: lit with a glow when ``color`` is given, dark otherwise."""
    x, y = center
    if color is None:
        pygame.draw.circle(surf, (60, 64, 72), center, radius)
        pygame.draw.circle(surf, (0, 0, 0, 120), center, radius, 1)
        return
    glow = pygame.Surface((radius * 6, radius * 6), pygame.SRCALPHA)
    for r in range(radius * 3, radius, -1):
        a = int(70 * (1 - (r - radius) / (radius * 2)) ** 2)
        pygame.draw.circle(glow, color + (a,), (radius * 3, radius * 3), r)
    surf.blit(glow, (x - radius * 3, y - radius * 3))
    pygame.draw.circle(surf, mix(color, (0, 0, 0), 0.25), center, radius)
    pygame.draw.circle(surf, color, center, radius - 1)
    pygame.draw.circle(surf, mix(color, (255, 255, 255), 0.75), (x - radius // 3, y - radius // 3), max(1, radius // 3))


def pill(surf: pygame.Surface, pos: tuple[int, int], value: str, color: Color, size: int,
         light: Optional[Color] = None, measure_only: bool = False) -> pygame.Rect:
    """Solid status pill with white bold text, optionally led by a small LED."""
    face = font("body", size, bold=True)
    img = face.render(value, True, (255, 255, 255))
    lead = size + 4 if light is not None else 0
    rect = pygame.Rect(pos, (img.get_width() + size * 2 + lead, img.get_height() + size // 2 + 4))
    if measure_only:
        return rect
    shadow(surf, rect, rect.h // 2, 50, blur=4, dy=2)
    surf.blit(_rounded_gradient(rect.w, rect.h, rect.h // 2, mix(color, (255, 255, 255), 0.12), mix(color, (0, 0, 0), 0.1)),
              rect.topleft)
    if light is not None:
        led(surf, (rect.x + size + 1, rect.centery), max(3, size // 3), light)
    surf.blit(img, img.get_rect(midleft=(rect.x + size + lead, rect.centery)))
    return rect


# ---- Sliding selector ------------------------------------------------------

class Selector:
    """Segmented control with one thumb that slides between options."""

    def __init__(self, options: list[tuple[str, str]], value: str, accent: bool = False) -> None:
        self.options = options  # (value, label)
        self.value = value
        self.accent = accent
        self._x: Optional[float] = None
        self._w: Optional[float] = None
        self.hit: list[tuple[pygame.Rect, str]] = []

    def measure(self, size: int) -> tuple[int, int]:
        """Width and height the selector will take at ``size``."""
        face = font("body", size, bold=True)
        widths = [face.size(lbl)[0] + 2 * size for _, lbl in self.options]
        return sum(widths) + 8, face.get_height() + size // 2 + 18

    def draw(self, surf: pygame.Surface, pos: tuple[int, int], theme: Theme, size: int, reduce_motion: bool) -> pygame.Rect:
        face = font("body", size, bold=True)
        pad_x, pad = size, 4
        widths = [face.size(lbl)[0] + 2 * pad_x for _, lbl in self.options]
        h = face.get_height() + size // 2 + 10
        track = pygame.Rect(pos, (sum(widths) + 2 * pad, h + 2 * pad))
        well(surf, track, track.h // 2, theme)
        self.hit = []
        x = track.x + pad
        target_x = target_w = 0.0
        for (val, _), w in zip(self.options, widths):
            self.hit.append((pygame.Rect(x, track.y + pad, w, h), val))
            if val == self.value:
                target_x, target_w = x, w
            x += w
        if self._x is None or reduce_motion:
            self._x, self._w = target_x, target_w
        else:
            self._x += (target_x - self._x) * 0.28
            self._w += (target_w - self._w) * 0.28
        thumb = pygame.Rect(int(round(self._x)), track.y + pad, int(round(self._w)), h)
        top, bottom = (theme.primary_top, theme.primary_bottom) if self.accent else (theme.key_top, theme.key_bottom)
        shadow(surf, thumb, thumb.h // 2, theme.shadow, blur=4, dy=3)
        surf.blit(_rounded_gradient(thumb.w, thumb.h, thumb.h // 2, top, bottom), thumb.topleft)
        _top_highlight(surf, thumb, thumb.h // 2, theme.highlight)
        for (rect, val), (_, lbl) in zip(self.hit, self.options):
            on = val == self.value
            color = (theme.primary_text if self.accent else theme.key_text) if on else theme.muted
            text(surf, rect.center, lbl, face, color, anchor="center")
        return track

    def click(self, pos: tuple[int, int]) -> Optional[str]:
        for rect, val in self.hit:
            if rect.collidepoint(pos):
                self.value = val
                return val
        return None


# ---- Instruments -----------------------------------------------------------

def dial(surf: pygame.Surface, center: tuple[int, int], radius: int, value_deg: Optional[float], theme: Theme) -> None:
    """Pointing-error dial, 0-10 deg over 270 deg of sweep; needle pegs at 10."""
    cx, cy = center
    shadow(surf, pygame.Rect(cx - radius, cy - radius, 2 * radius, 2 * radius), radius, theme.shadow, blur=8, dy=6)
    # Gold bezel, lit from the top left.
    for i in range(radius, int(radius * 0.86), -1):
        t = (radius - i) / (radius * 0.14)
        pygame.draw.circle(surf, mix(ND_GOLD_LIGHT, ND_GOLD_DARK, t), center, i)
    for k in range(48):
        a = k / 48 * 2 * math.pi
        shade = 0.5 + 0.5 * math.cos(a - math.radians(225))
        p = (cx + math.cos(a) * radius * 0.93, cy + math.sin(a) * radius * 0.93)
        pygame.draw.circle(surf, mix(ND_GOLD_DARK, (238, 222, 170), shade), p, max(1, radius // 14))
    face_r = int(radius * 0.84)
    for i in range(face_r, 0, -1):
        pygame.draw.circle(surf, mix(theme.face_top, theme.face_bottom, 1 - i / face_r), (cx, cy - face_r // 6 + i // 6), i)
    pygame.draw.circle(surf, (0, 0, 0, 60), center, face_r, 2)

    def at(deg: float, r: float) -> tuple[float, float]:
        a = math.radians(-225 + deg * 27)  # 0 deg at lower left, clockwise
        return cx + math.cos(a) * r, cy + math.sin(a) * r

    for k in range(11):
        major = k % 5 == 0
        pygame.draw.line(surf, theme.tick, at(k, face_r * (0.70 if major else 0.78)), at(k, face_r * 0.9), 3 if major else 1)
        if major:
            text(surf, tuple(int(v) for v in at(k, face_r * 0.52)), str(k), font("mono", max(10, radius // 8)), theme.tick,
                 anchor="center")
    green = [at(d, face_r * 0.95) for d in np.linspace(0.0, 1.0, 8)]
    pygame.draw.lines(surf, ND_GREEN, False, green, 4)
    text(surf, (cx, cy + int(face_r * 0.45)), "deg", font("mono", max(9, radius // 10)), theme.ink_dim, anchor="center")
    if value_deg is not None and np.isfinite(value_deg):
        tip = at(min(max(value_deg, 0.0), 10.0), face_r * 0.82)
        tail = at(min(max(value_deg, 0.0), 10.0) + 5.0, face_r * 0.18)
        pygame.draw.line(surf, theme.ink, tail, tip, 4)
    pygame.draw.circle(surf, ND_GOLD, center, max(4, radius // 11))
    pygame.draw.circle(surf, ND_GOLD_LIGHT, center, max(4, radius // 11), 2)


def ladder(surf: pygame.Surface, rect: pygame.Rect, fraction: float, theme: Theme, horizontal: bool = False,
           alarm: bool = False) -> None:
    """Signed LED ladder in a squared slot: lights from the middle toward ``fraction`` in [-1, 1]."""
    well(surf, rect, 5, theme, theme.face_bottom, theme.face_top)
    fraction = float(np.clip(fraction, -1.0, 1.0))
    inner = rect.inflate(-8, -8)
    length = inner.w if horizontal else inner.h
    n = max(8, length // 6)
    seg = length / n
    lit = int(round(abs(fraction) * n / 2))
    mid = n // 2
    ink = DESTRUCTIVE if alarm else theme.ink
    for i in range(n):
        # Index from the middle outward on the side the value points to.
        on = (fraction > 0 and mid <= i < mid + lit) or (fraction < 0 and mid - lit <= i < mid)
        color = ink if on else mix(theme.face_top, ink, 0.12)
        if horizontal:
            r = pygame.Rect(int(inner.x + i * seg) + 1, inner.y, max(1, int(seg) - 2), inner.h)
        else:
            j = n - 1 - i  # positive values light upward
            r = pygame.Rect(inner.x, int(inner.y + j * seg) + 1, inner.w, max(1, int(seg) - 2))
        pygame.draw.rect(surf, color, r, border_radius=1)
    if horizontal:
        pygame.draw.line(surf, theme.tick, (inner.centerx, rect.y + 2), (inner.centerx, rect.bottom - 3), 1)
    else:
        pygame.draw.line(surf, theme.tick, (rect.x + 2, inner.centery), (rect.right - 3, inner.centery), 1)


def lcd(surf: pygame.Surface, rect: pygame.Rect, caption: str, value: str, theme: Theme, size: int) -> None:
    """Recessed readout with a small caption above the value."""
    well(surf, rect, 12, theme, theme.face_bottom, theme.face_top)
    text(surf, (rect.x + 12, rect.y + 7), caption.upper(), font("body", max(9, size * 2 // 3), bold=True), theme.ink_dim,
         tracking=1)
    text(surf, (rect.x + 12, rect.bottom - 7), value, font("mono", size, bold=True), theme.ink, anchor="bottomleft")


@lru_cache(maxsize=8)
def monogram(height: int) -> Optional[pygame.Surface]:
    """The Notre Dame monogram, unaltered, scaled to ``height`` pixels."""
    path = ASSETS / "nd-monogram.svg"
    try:
        img = pygame.image.load(str(path))
    except (pygame.error, FileNotFoundError):
        return None
    w = int(img.get_width() * height / img.get_height())
    return pygame.transform.smoothscale(img.convert_alpha() if pygame.display.get_init() and pygame.display.get_surface() else img, (w, height))
