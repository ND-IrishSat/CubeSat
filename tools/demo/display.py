"""Banquet demo: pygame/OpenGL window that draws each ``Frame`` from the loop.

Purpose:  Show the satellite turning (true attitude, plus a faint outline of
          the target attitude), sun and station arrows, the active mode, and
          per-wheel speed and torque, inside a flight-console layout
          (``console_ui.py``): mode lights, pointing dial, wheel and torquer
          gauges, readouts, and controls.
Inputs:   ``tools/demo/run_demo.DemoLoop`` frames, speed-up, window size.
Outputs:  A window (or one saved screenshot).

Controls (mouse or keys): Space pause, R restart, T light/dark, 1 normal,
2 detumble, 3 operational, [ and ] slower/faster, Esc quit. Modes switch
on their own (the real executive).
Status:   [NEW] demo-only, not flight code
Port from: reuses ``rotate_points_by_quaternion`` and ``Draw`` from
           tools/analysis/visualizer.py (the 2024 banquet visualizer); the
           wheel circles follow its construction.

Needs (demo-only, not in requirements.txt):
    .venv/bin/pip install pygame PyOpenGL pyquaternion matplotlib
(matplotlib is only there because visualizer.py imports it.)

Quaternion note: visualizer.py rotates with pyquaternion, which expects the
textbook body -> inertial quaternion. Ours map inertial -> body, so the
display passes the conjugate (``body_to_view``).

The 3D view is the inertial frame: the sun arrow stays fixed while the
satellite turns under it.
"""
from __future__ import annotations

from typing import Optional

import numpy as np
import pygame
from OpenGL.GL import (
    GL_SCISSOR_TEST, glScissor,
    GL_BLEND, GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST, GL_LINE_LOOP, GL_LINES,
    GL_MODELVIEW, GL_ONE_MINUS_SRC_ALPHA, GL_PROJECTION, GL_QUADS, GL_RGB, GL_RGBA,
    GL_SRC_ALPHA, GL_UNSIGNED_BYTE, glBegin, glBlendFunc, glClear, glClearColor,
    glColor4f, glDisable, glDrawPixels, glEnable, glEnd, glLineWidth, glLoadIdentity,
    glMatrixMode, glOrtho, glReadPixels, glVertex2f, glVertex3fv, glViewport, glWindowPos2d,
)
from OpenGL.GLU import gluLookAt, gluPerspective

from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.datatypes.vector_types import Quat

from tools.analysis.visualizer import Draw, rotate_points_by_quaternion
from tools.demo import console_ui as ui

# ---- Look (placeholders, tweak freely) ----
FPS = 30
BACKGROUND = tuple(c / 255 for c in ui.SPACE)
CAMERA_EYE = np.array([6.0, -7.0, 4.0])
VIEW_SCALE = 10.0  # 1 m of satellite = 10 view units (2U box -> 1 x 1 x 2.27)
WHEEL_BAR_RPM = 1000.0  # bar full scale; demo speeds stay well under the 5310 RPM limit
ON_TARGET_DEG = 5.0  # "ON TARGET" below this (the error includes sensor noise and free roll)
COLORS = {
    "body": (0.55, 0.58, 0.62, 1.0),
    "panel": (0.11, 0.31, 0.56, 1.0),  # ND bright blue
    "patch": (0.68, 0.57, 0.26, 1.0),  # ND gold
    "edge": (0.95, 0.95, 0.95, 1.0),
    "target": (0.30, 0.90, 1.00, 0.9),
    "sun": (1.00, 0.85, 0.20, 1.0),
    "station_on": (0.20, 0.80, 0.45, 1.0),
    "station_off": (0.35, 0.35, 0.40, 1.0),
    # Body x, y, z axes: kept away from the sun (yellow) and station (green) colours.
    "axes": ((1.0, 0.35, 0.35, 0.8), (0.80, 0.50, 1.00, 0.8), (0.80, 0.80, 0.80, 0.8)),
    "panel_arrow": (0.35, 0.55, 1.00, 1.0),
    "patch_arrow": (1.00, 0.70, 0.20, 1.0),
    "text": (235, 235, 240),
    "accent": (120, 220, 255),
}

_BOX_EDGES = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
              (0, 4), (1, 5), (2, 6), (3, 7)]
_AXIS_EDGES = ((0, 1),)


# ---- Pure helpers (tested without a window) ----

def body_to_view(q: Quat) -> Quat:
    """Quaternion for visualizer.py: conjugate of our inertial -> body ``q``."""
    q = np.asarray(q, dtype=np.float64)
    return np.array([q[0], -q[1], -q[2], -q[3]])


def wheel_bar(speed_radps: float, max_speed_radps: float) -> tuple[float, tuple[int, int, int]]:
    """Signed bar fill in [-1, 1] (full scale WHEEL_BAR_RPM) and a colour by limit use."""
    rpm = speed_radps * 60.0 / (2.0 * np.pi)
    fill = float(np.clip(rpm / WHEEL_BAR_RPM, -1.0, 1.0))
    use = abs(speed_radps) / max_speed_radps
    color = (80, 210, 110) if use < 0.5 else (235, 200, 60) if use < 0.8 else (235, 70, 60)
    return fill, color


def hud_lines(frame, warp: float, t_start: float) -> list[str]:
    """Text overlay lines for one frame."""
    elapsed = frame.t - t_start
    mode = getattr(frame, "mode", Mode.OPERATIONAL)
    if mode is Mode.DETUMBLE:
        name, aim = "DETUMBLE", f"Body rate: {np.degrees(getattr(frame, 'rate_rad_s', 0.0)):5.2f} deg/s"
    elif mode is Mode.ORIENT_TRANSITION:
        name, aim = "ORIENT", f"Solar panel -> sun:    {np.degrees(frame.panel_sun_angle_rad):5.2f} deg"
    elif frame.submode is SubMode.GROUND_POINT:
        name, aim = "GROUND POINT", f"Comm patch -> station: {np.degrees(frame.patch_station_angle_rad):5.2f} deg"
    elif frame.submode is SubMode.GPS_POINT:
        name, aim = "GPS POINT", f"GPS patch -> zenith:  {np.degrees(getattr(frame, 'patch_zenith_angle_rad', 0.0)):5.2f} deg"
    elif frame.submode is SubMode.MOMENTUM_DUMP:
        name, aim = "MOMENTUM DUMP", f"Solar panel -> sun:    {np.degrees(frame.panel_sun_angle_rad):5.2f} deg"
    else:
        name, aim = "SUN POINT", f"Solar panel -> sun:    {np.degrees(frame.panel_sun_angle_rad):5.2f} deg"
    station = "in view" if frame.station_visible else "below horizon"
    error_deg = np.degrees(frame.pointing_error_rad)
    if not np.isfinite(error_deg):
        status_line = "Satellite vs target:   --  (no target while detumbling)"
    else:
        status = "ON TARGET" if error_deg < ON_TARGET_DEG else "TURNING TO TARGET"
        status_line = f"Satellite vs target: {error_deg:5.1f} deg  ({status})"
    return [
        "SHAMROCK",
        f"Mode: {name}",
        status_line,
        aim,
        f"Ground station (Notre Dame): {station}",
        f"Mission time T+{int(elapsed // 60):02d}:{int(elapsed % 60):02d}   speed-up {warp:.1f}x",
    ]


def parse_size(text: str) -> tuple[int, int]:
    """'1280x720' -> (1280, 720)."""
    try:
        w, h = (int(part) for part in text.lower().split("x"))
    except ValueError as exc:
        raise ValueError(f"size must look like 1280x720, got {text!r}") from exc
    if w <= 0 or h <= 0:
        raise ValueError("size must be positive")
    return w, h


def _box_vertices(dims_m: np.ndarray) -> np.ndarray:
    hx, hy, hz = 0.5 * VIEW_SCALE * np.asarray(dims_m)
    return np.array([[hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz], [-hx, -hy, -hz],
                     [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz], [-hx, -hy, hz]])


def _face_for_normal(vertices: np.ndarray, normal: np.ndarray) -> list[int]:
    """Indices of the 4 box vertices on the face whose outward normal is ``normal``."""
    axis = int(np.argmax(np.abs(normal)))
    sign = np.sign(normal[axis])
    return [i for i, v in enumerate(vertices) if np.sign(v[axis]) == sign]


def _ordered_face(vertices: np.ndarray, idx: list[int], normal: np.ndarray) -> list[int]:
    """Order a face's 4 vertices around its centre so GL_QUADS draws a square."""
    pts = vertices[idx]
    centre = pts.mean(axis=0)
    u = pts[0] - centre
    v = np.cross(normal, u)
    angles = np.arctan2((pts - centre) @ v, (pts - centre) @ u)
    return [idx[i] for i in np.argsort(angles)]


class DemoDisplay:
    """The demo window: the 3D view inside a console."""

    def __init__(self, spacecraft, size: tuple[int, int] = (1280, 720), fullscreen: bool = False,
                 theme: str = "dark", preset: str = "normal") -> None:
        pygame.init()
        flags = pygame.DOUBLEBUF | pygame.OPENGL | (pygame.FULLSCREEN if fullscreen else 0)
        pygame.display.set_mode(size, flags)
        pygame.display.set_caption("SHAMROCK simulator")
        self.size = pygame.display.get_surface().get_size()
        self.theme = ui.THEMES[theme]
        self.paused = False
        self.preset = ui.Selector([("normal", "Normal"), ("detumble", "Detumble"), ("operational", "Operational")], preset, accent=True)
        self.speed = ui.Selector([("0.5", "\u00bd\u00d7"), ("1", "1\u00d7"), ("2", "2\u00d7")], "1")
        self.theme_select = ui.Selector([("light", "Light"), ("dark", "Dark")], theme)
        self._buttons: dict[str, pygame.Rect] = {}
        self._layout()

        self.box = _box_vertices(spacecraft.dimensions)
        self.panel_face = _ordered_face(self.box, _face_for_normal(self.box, spacecraft.panel_normal_body),
                                        spacecraft.panel_normal_body)
        self.patch_normal = np.asarray(spacecraft.comm_patch_normal_body, dtype=np.float64)
        self.panel_normal = np.asarray(spacecraft.panel_normal_body, dtype=np.float64)
        self.faces = []
        for axis in range(3):
            for sign in (1.0, -1.0):
                n = np.zeros(3)
                n[axis] = sign
                self.faces.append((n, _ordered_face(self.box, _face_for_normal(self.box, n), n)))
        self.patch_square = self._patch_square()
        self.wheel_circles = self._wheel_circles(spacecraft.wheel_matrix)
        self.max_wheel_speed = spacecraft.wheels[0].max_speed
        self.max_dipole = max(t.dipole_per_amp * min(t.max_voltage / t.resistance, t.max_current)
                              for t in spacecraft.torquers) if spacecraft.torquers else 1.0

        glEnable(GL_DEPTH_TEST)
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

    def _layout(self) -> None:
        w, h = self.size
        self.s = s = min(w / 1280.0, h / 720.0)
        m = int(18 * s)
        header = int(64 * s)
        right = int(max(360 * s, min(480 * s, 0.32 * w)))
        controls = int(138 * s)
        self.margin, self.header_h, self.right_w = m, header, right
        self.view = pygame.Rect(m, header + m, w - right - 3 * m, h - header - controls - 3 * m)
        self.column = pygame.Rect(self.view.right + m, header + m, right, h - header - 2 * m)
        self.controls = pygame.Rect(m, self.view.bottom + m, self.view.w, controls)
        self._background: dict[str, pygame.Surface] = {}

    # ---- Geometry ----

    def _patch_square(self) -> np.ndarray:
        """Small square on the comm patch face, just outside it."""
        n = self.patch_normal
        axis = int(np.argmax(np.abs(n)))
        offset = np.abs(self.box[:, axis]).max() * 1.01
        u, v = [np.eye(3)[k] for k in range(3) if k != axis]
        s = 0.3
        centre = n * offset
        return np.array([centre + s * (a * u + b * v) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])

    def _wheel_circles(self, wheel_matrix: np.ndarray) -> list[np.ndarray]:
        """One circle per wheel, outside the box along its spin axis (as in visualizer.py)."""
        theta = np.linspace(0.0, 2.0 * np.pi, 60, endpoint=False)
        circles = []
        for axis in np.asarray(wheel_matrix).T:
            a = axis / np.linalg.norm(axis)
            u = np.cross(a, [0.0, 0.0, 1.0] if abs(a[2]) < 0.9 else [1.0, 0.0, 0.0])
            u /= np.linalg.norm(u)
            v = np.cross(a, u)
            reach = np.max(np.abs(self.box @ a)) * 1.15
            circles.append(np.array([reach * a + 0.35 * (np.cos(t) * u + np.sin(t) * v) for t in theta]))
        return circles

    # ---- Drawing ----

    def _quad(self, pts: np.ndarray, color) -> None:
        glColor4f(*color)
        glBegin(GL_QUADS)
        for p in pts:
            glVertex3fv(p)
        glEnd()

    def _line(self, a, b, color, width: float = 3.0) -> None:
        glLineWidth(width)
        glColor4f(*color)
        Draw(np.array([a, b]), _AXIS_EDGES)

    def _draw_satellite(self, frame) -> None:
        q_view = body_to_view(frame.q_true)
        box = rotate_points_by_quaternion(self.box, q_view)
        for n, idx in self.faces:
            color = COLORS["panel"] if np.allclose(n, self.panel_normal) else COLORS["body"]
            # Lit by the sun: a face turned toward it is brighter.
            shade = 0.5 + 0.5 * max(0.0, float(np.dot(n, frame.sun_body)))
            self._quad(box[idx], (color[0] * shade, color[1] * shade, color[2] * shade, color[3]))
        self._quad(rotate_points_by_quaternion(self.patch_square, q_view), COLORS["patch"])

        glLineWidth(2.0)
        glColor4f(*COLORS["edge"])
        Draw(box, _BOX_EDGES)

        for circle, speed in zip(self.wheel_circles, frame.wheel_speeds):
            _, rgb = wheel_bar(speed, self.max_wheel_speed)
            glColor4f(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, 1.0)
            pts = rotate_points_by_quaternion(circle, q_view)
            Draw(pts, [(i, (i + 1) % len(pts)) for i in range(len(pts))])

        for axis, color in zip(np.eye(3), COLORS["axes"]):
            tip = rotate_points_by_quaternion(np.array([axis * 2.2]), q_view)[0]
            self._line(np.zeros(3), tip, color, 1.5)

        # What is being pointed: these overlap the sun / station arrows when on target.
        for normal, color in ((self.panel_normal, COLORS["panel_arrow"]),
                              (self.patch_normal, COLORS["patch_arrow"])):
            base, tip = rotate_points_by_quaternion(
                np.array([normal * np.max(np.abs(self.box @ normal)), normal * 3.6]), q_view)
            self._line(base, tip, color, 2.5)

        # Cyan outline: where the controller is turning the satellite to.
        target = rotate_points_by_quaternion(self.box * 1.02, body_to_view(frame.q_target))
        glLineWidth(2.5)
        glColor4f(*COLORS["target"])
        Draw(target, _BOX_EDGES)

    def _draw_arrows(self, frame) -> None:
        q_view = body_to_view(frame.q_true)
        sun = rotate_points_by_quaternion(np.array([frame.sun_body]), q_view)[0]
        station = rotate_points_by_quaternion(np.array([frame.station_body]), q_view)[0]
        self._line(np.zeros(3), 4.0 * sun, COLORS["sun"], 4.0)
        station_color = COLORS["station_on"] if frame.station_visible else COLORS["station_off"]
        self._line(np.zeros(3), 4.0 * station, station_color, 4.0 if frame.station_visible else 1.5)


    # ---- Console -------------------------------------------------------

    def _page(self) -> pygame.Surface:
        """Faceplate, bezel and the transparent hole for the 3D view (cached per theme)."""
        theme = self.theme
        if theme.name not in self._background:
            surf = pygame.Surface(self.size, pygame.SRCALPHA)
            surf.blit(ui._rounded_gradient(self.size[0], self.size[1], 0, theme.page_top, theme.page_bottom), (0, 0))
            radius = int(22 * self.s)
            ui.well(surf, self.view.inflate(int(14 * self.s), int(14 * self.s)), radius + 6, theme)
            pygame.draw.rect(surf, (0, 0, 0, 0), self.view, border_radius=radius)
            # Engraved groove under the nameplate.
            y = self.header_h + self.margin // 2
            pygame.draw.line(surf, (0, 0, 0, 40 if theme.name == "light" else 160), (self.margin, y), (self.size[0] - self.margin, y))
            pygame.draw.line(surf, (255, 255, 255, 200 if theme.name == "light" else 18), (self.margin, y + 1), (self.size[0] - self.margin, y + 1))
            self._background[theme.name] = surf
        return self._background[theme.name].copy()

    def _console(self, frame, warp: float, t_start: float) -> pygame.Surface:
        theme, s = self.theme, self.s
        surf = self._page()
        self._buttons = {}
        self._nameplate(surf, frame, warp, t_start)
        self._view_overlay(surf, frame, warp, t_start)
        self._controls(surf, frame)
        self._instruments(surf, frame)
        return surf

    def _nameplate(self, surf, frame, warp, t_start) -> None:
        theme, s, m = self.theme, self.s, self.margin
        hdr = pygame.Rect(m, m // 2, self.size[0] - 2 * m, self.header_h)
        well_rect = pygame.Rect(hdr.x, hdr.y + int(6 * s), int(66 * s), self.header_h - int(12 * s))
        ui.well(surf, well_rect, int(14 * s), theme, (250, 250, 251) if theme.name == "light" else (232, 232, 235),
                (236, 236, 239) if theme.name == "light" else (214, 214, 218))
        mark = ui.monogram(int(well_rect.h * 0.7))
        if mark is not None:
            surf.blit(mark, mark.get_rect(center=well_rect.center))
        x = well_rect.right + int(14 * s)
        ui.text(surf, (x, well_rect.y - int(2 * s)), "SHAMROCK", ui.font("heading", int(34 * s), bold=True), theme.text,
                tracking=int(3 * s))
        ui.text(surf, (x, well_rect.bottom + int(2 * s)), "CUBESAT SIMULATOR \u00b7 IRISHSAT \u00b7 NOTRE DAME",
                ui.font("body", int(11 * s), bold=True), theme.muted, anchor="bottomleft", tracking=int(2 * s))

        right = hdr.right
        tw, th = self.theme_select.measure(int(13 * s))
        theme_pos = (right - tw, hdr.centery - th // 2)
        self.theme_select.draw(surf, theme_pos, theme, int(13 * s), False)
        state, color = ("Paused", ui.ACCENT_GRAY) if self.paused else ("Running", ui.ND_GREEN)
        size = int(12 * s)
        light = None if self.paused else (150, 255, 180)
        width = ui.pill(surf, (0, 0), state, color, size, light=(0, 0, 0), measure_only=True).w
        pill = ui.pill(surf, (theme_pos[0] - width - int(16 * s), hdr.centery - int(13 * s)), state, color, size, light=light or (60, 64, 72))
        elapsed = frame.t - t_start
        met = f"T+{int(elapsed // 3600):02d}:{int(elapsed % 3600 // 60):02d}:{int(elapsed % 60):02d}"
        cell = pygame.Rect(pill.x - int(216 * s), hdr.y + int(4 * s), int(200 * s), self.header_h - int(8 * s))
        ui.lcd(surf, cell, f"Mission elapsed \u00b7 {warp:.0f}\u00d7", met, theme, int(18 * s))

    def _view_overlay(self, surf, frame, warp, t_start) -> None:
        s, v = self.s, self.view
        lines = hud_lines(frame, warp, t_start)
        face, big = ui.font("body", int(14 * s)), ui.font("heading", int(22 * s), bold=True)
        light = (232, 236, 244)
        ui.text(surf, (v.x + int(18 * s), v.y + int(14 * s)), lines[1].replace("Mode: ", ""), big, ui.ND_GOLD_BRIGHT,
                tracking=int(2 * s))
        for i, line in enumerate(lines[2:5]):
            ui.text(surf, (v.x + int(18 * s), v.y + int(48 * s) + i * int(21 * s)), line, face, light)
        reason = getattr(frame, "mode_reason", "")
        if reason:
            ui.text(surf, (v.x + int(18 * s), v.y + int(48 * s) + 3 * int(21 * s)), f"Why: {reason}", face, (150, 160, 180))
        self._draw_key(surf, v.right - int(270 * s), v.y + int(14 * s))
        px, py = v.x + int(18 * s), v.bottom - int(46 * s)
        for value, color in self._status(frame):
            r = ui.pill(surf, (px, py), value, color, int(12 * s))
            px = r.right + int(8 * s)
        hint = "Space pause \u00b7 R restart \u00b7 T theme \u00b7 1 normal \u00b7 2 detumble \u00b7 3 operational \u00b7 [ ] speed \u00b7 Esc quit"
        ui.text(surf, (v.right - int(18 * s), v.bottom - int(14 * s)), hint, ui.font("body", int(11 * s)), (120, 130, 150),
                anchor="bottomright")

    def _draw_key(self, surf, x: int, y: int) -> None:
        """Color key: one swatch and label per thing drawn in 3D."""
        s = self.s
        face = ui.font("body", int(12 * s))
        ui.text(surf, (x, y), "KEY", ui.font("heading", int(13 * s), bold=True), ui.ND_GOLD_BRIGHT, tracking=int(2 * s))

        def rgb(c):
            return tuple(int(255 * v) for v in c[:3])

        rows = [
            ("box", COLORS["edge"], "Satellite now"),
            ("box", COLORS["target"], "Where it is turning to"),
            ("bar", COLORS["sun"], "Sun direction"),
            ("bar", COLORS["station_on"], "Ground station (gray = out of view)"),
            ("bar", COLORS["panel_arrow"], "Solar panel facing"),
            ("bar", COLORS["patch_arrow"], "Comm antenna facing"),
            ("bar", COLORS["axes"][0], "Body x"), ("bar", COLORS["axes"][1], "Body y"), ("bar", COLORS["axes"][2], "Body z"),
        ]
        for i, (kind, color, text_) in enumerate(rows):
            ry = y + int(22 * s) + i * int(18 * s)
            if kind == "box":
                pygame.draw.rect(surf, rgb(color), (x, ry + int(2 * s), int(14 * s), int(11 * s)), 2)
            else:
                pygame.draw.rect(surf, rgb(color), (x, ry + int(6 * s), int(22 * s), max(2, int(3 * s))))
            ui.text(surf, (x + int(30 * s), ry), text_, face, (210, 216, 228))

    def _controls(self, surf, frame) -> None:
        theme, s, c = self.theme, self.s, self.controls
        size = int(13 * s)
        y = c.y + int(4 * s)
        key = pygame.Rect(c.x + int(4 * s), y, int(52 * s), int(52 * s))
        face = ui.raised(surf, key, key.h // 2, theme.primary_top, theme.primary_bottom, theme, pressed=False)
        self._buttons["pause"] = key
        cx, cy = face.center
        if self.paused:
            pygame.draw.polygon(surf, theme.primary_text, [(cx - int(7 * s), cy - int(10 * s)), (cx - int(7 * s), cy + int(10 * s)), (cx + int(11 * s), cy)])
        else:
            for dx in (-int(6 * s), int(3 * s)):
                pygame.draw.rect(surf, theme.primary_text, (cx + dx, cy - int(9 * s), int(5 * s), int(18 * s)), border_radius=1)
        x = key.right + int(16 * s)
        track = self.preset.draw(surf, (x, y + int(4 * s)), theme, size, False)
        x = track.right + int(12 * s)
        track = self.speed.draw(surf, (x, y + int(4 * s)), theme, size, False)
        restart_face = ui.font("body", size, bold=True)
        rw = restart_face.size("Restart")[0] + int(36 * s)
        restart = pygame.Rect(track.right + int(12 * s), y + int(4 * s), rw, track.h)
        ui.raised(surf, restart, restart.h // 2, theme.key_top, theme.key_bottom, theme)
        ui.text(surf, restart.center, "Restart", restart_face, theme.key_text, anchor="center")
        self._buttons["restart"] = restart

        # Readouts across the full width.
        cells = self._readouts(frame)
        gap = int(10 * s)
        cw = (c.w - gap * (len(cells) - 1)) // len(cells)
        for i, (caption, value) in enumerate(cells):
            r = pygame.Rect(c.x + i * (cw + gap), c.y + int(72 * s), cw, int(58 * s))
            ui.lcd(surf, r, caption, value, theme, int(18 * s))

    def _status(self, frame) -> list[tuple[str, tuple[int, int, int]]]:
        pills = [("Station in view", ui.ND_GREEN) if frame.station_visible else ("Station below horizon", ui.ACCENT_GRAY)]
        err = np.degrees(frame.pointing_error_rad)
        if not np.isfinite(err):
            pills.append(("Detumbling", ui.ACCENT_ORANGE))
        elif err < 1.0:
            pills.append(("On target", ui.ND_GREEN))
        elif err < ON_TARGET_DEG:
            pills.append(("Settling", ui.ACCENT_BLUE))
        else:
            pills.append(("Slewing", ui.ACCENT_ORANGE))
        if np.linalg.norm(getattr(frame, "dipole", np.zeros(3))) > 0.02:
            pills.append(("Torquers on", ui.ACCENT_TEAL))
        use = float(np.max(np.abs(frame.wheel_speeds))) / self.max_wheel_speed
        pills.append(("Wheel near limit", ui.DESTRUCTIVE) if use > 0.8 else ("Wheels nominal", ui.ND_GREEN))
        return pills

    def _readouts(self, frame) -> list[tuple[str, str]]:
        b = np.linalg.norm(getattr(frame, "b_body", np.zeros(3))) * 1e6
        return [
            ("Body rate", f"{np.degrees(getattr(frame, 'rate_rad_s', 0.0)):5.2f} \u00b0/s"),
            ("Field |B|", f"{b:5.1f} \u00b5T"),
            ("Wheel momentum", f"{getattr(frame, 'h_wheels', 0.0) * 1e3:4.2f} mN\u00b7m\u00b7s"),
            ("GPS fix age", f"{getattr(frame, 'gps_fix_age_s', 0.0) / 60:4.1f} min"),
        ]

    _MODE_LIGHTS = (
        ("Boot", "Start-up checks", Mode.BOOT, None),
        ("Detumble", "B-cross", Mode.DETUMBLE, None),
        ("Orient", "Find the sun", Mode.ORIENT_TRANSITION, None),
        ("Sun point", "Panel to sun", Mode.OPERATIONAL, SubMode.SUN_POINT),
        ("Momentum dump", "Unload wheels", Mode.OPERATIONAL, SubMode.MOMENTUM_DUMP),
        ("Ground point", "Notre Dame", Mode.OPERATIONAL, SubMode.GROUND_POINT),
        ("GPS point", "Patch to zenith", Mode.OPERATIONAL, SubMode.GPS_POINT),
    )

    def _instruments(self, surf, frame) -> None:
        theme, s, col = self.theme, self.s, self.column
        y = col.y
        ui.label(surf, (col.x, y), "Mode \u00b7 automatic", theme, int(13 * s))
        y += int(24 * s)
        mode = getattr(frame, "mode", Mode.OPERATIONAL)
        gap = int(10 * s)
        kw, kh = (col.w - gap) // 2, int(50 * s)
        for i, (name, sub, m, sm) in enumerate(self._MODE_LIGHTS):
            r = pygame.Rect(col.x + (i % 2) * (kw + gap), y + (i // 2) * (kh + gap), kw, kh)
            on = mode is m and (sm is None or frame.submode is sm)
            face = ui.raised(surf, r, int(16 * s), theme.key_top, theme.key_bottom, theme, pressed=on)
            ui.led(surf, (face.x + int(16 * s), face.centery), max(3, int(5 * s)), ui.ND_GOLD_BRIGHT if on else None)
            ui.text(surf, (face.x + int(30 * s), face.y + int(7 * s)), name, ui.font("body", int(14 * s), bold=True), theme.key_text)
            ui.text(surf, (face.x + int(30 * s), face.bottom - int(7 * s)), sub, ui.font("body", int(11 * s)), theme.muted,
                    anchor="bottomleft")
        y += 4 * (kh + gap) + int(10 * s)  # seven lights in two columns

        ui.label(surf, (col.x, y), "Pointing error", theme, int(13 * s))
        y += int(24 * s)
        radius = int(68 * s)
        err = np.degrees(frame.pointing_error_rad)
        ui.dial(surf, (col.x + radius + int(4 * s), y + radius), radius, err if np.isfinite(err) else None, theme)
        rx = col.x + 2 * radius + int(22 * s)
        rw = col.right - rx
        ui.lcd(surf, pygame.Rect(rx, y + int(6 * s), rw, int(58 * s)), "Error",
               f"{err:5.2f}\u00b0" if np.isfinite(err) else "  --", theme, int(20 * s))
        aim = hud_lines(frame, 1.0, 0.0)[3]
        caption, _, value = aim.partition(":")
        ui.lcd(surf, pygame.Rect(rx, y + int(74 * s), rw, int(58 * s)), caption.strip(), value.strip().replace(" deg", "\u00b0"),
               theme, int(18 * s))
        y += 2 * radius + int(16 * s)

        half = (col.w - int(16 * s)) // 2
        ui.label(surf, (col.x, y), "Wheels \u00b7 rpm", theme, int(13 * s))
        ui.label(surf, (col.x + half + int(16 * s), y), "Torquers \u00b7 A\u00b7m\u00b2", theme, int(13 * s))
        y += int(24 * s)
        gauge_h = max(int(60 * s), col.bottom - y - int(22 * s))
        n = len(frame.wheel_speeds)
        slot_w = min(int(30 * s), (half - (n - 1) * int(10 * s)) // max(n, 1))
        pitch = max(slot_w + int(10 * s), (half - slot_w) // max(n - 1, 1))
        for i, (speed, name) in enumerate(zip(frame.wheel_speeds, "XYZ" if n == 3 else [str(k + 1) for k in range(n)])):
            x = col.x + i * pitch
            rpm = speed * 60.0 / (2.0 * np.pi)
            use = abs(speed) / self.max_wheel_speed
            ui.ladder(surf, pygame.Rect(x, y, slot_w, gauge_h - int(34 * s)), rpm / WHEEL_BAR_RPM, theme, alarm=use > 0.8)
            ui.text(surf, (x + slot_w // 2, y + gauge_h - int(32 * s)), name, ui.font("mono", int(11 * s), bold=True),
                    theme.muted, anchor="midtop")
            ui.text(surf, (x + slot_w // 2, y + gauge_h - int(17 * s)), f"{rpm:+.0f}", ui.font("mono", int(11 * s)),
                    theme.text, anchor="midtop")
        ui.text(surf, (col.x, col.bottom - int(2 * s)), f"\u00b1{WHEEL_BAR_RPM:.0f} full scale",
                ui.font("mono", int(10 * s)), theme.muted, anchor="bottomleft")
        tx = col.x + half + int(16 * s)
        dipole = getattr(frame, "dipole", np.zeros(3))
        bar_h = int(22 * s)
        for i, axis in enumerate("XYZ"):
            by = y + i * (bar_h + int(12 * s))
            ui.text(surf, (tx, by + bar_h // 2), axis, ui.font("mono", int(12 * s), bold=True), theme.muted, anchor="midleft")
            ui.ladder(surf, pygame.Rect(tx + int(18 * s), by, col.right - tx - int(18 * s), bar_h), dipole[i] / self.max_dipole,
                      theme, horizontal=True)
        ui.text(surf, (tx, y + 3 * (bar_h + int(12 * s))), f"\u00b1{self.max_dipole:.2f} full scale",
                ui.font("mono", int(10 * s)), theme.muted)
        currents = getattr(frame, "torquer_currents", np.zeros(3))
        ui.lcd(surf, pygame.Rect(tx, y + 3 * (bar_h + int(12 * s)) + int(22 * s), col.right - tx, int(54 * s)),
               "Coil current", f"{np.max(np.abs(currents)) * 1000:5.1f} mA", theme, int(17 * s))

    def click(self, pos) -> Optional[tuple[str, str]]:
        """Handle a mouse click; returns an action or None."""
        for name, rect in self._buttons.items():
            if rect.collidepoint(pos):
                return (name, "")
        for kind, selector in (("preset", self.preset), ("speed", self.speed), ("theme", self.theme_select)):
            value = selector.click(pos)
            if value is not None:
                return (kind, value)
        return None

    def set_theme(self, name: str) -> None:
        self.theme = ui.THEMES[name]
        self.theme_select.value = name

    # ---- Frame ---------------------------------------------------------

    def draw(self, frame, warp: float, t_start: float, flip: bool = True) -> None:
        """Render one frame and (by default) flip the window."""
        w, h = self.size
        v = self.view
        glDisable(GL_SCISSOR_TEST)
        glViewport(0, 0, w, h)
        glClearColor(*(c / 255 for c in self.theme.page_bottom), 1.0)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

        # 3D view, in its own viewport (GL's origin is bottom left).
        glEnable(GL_SCISSOR_TEST)
        glScissor(v.x, h - v.bottom, v.w, v.h)
        glViewport(v.x, h - v.bottom, v.w, v.h)
        glClearColor(*BACKGROUND, 1.0)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glEnable(GL_DEPTH_TEST)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(40.0, v.w / v.h, 0.1, 100.0)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        gluLookAt(*CAMERA_EYE, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        self._draw_arrows(frame)
        self._draw_satellite(frame)
        glDisable(GL_SCISSOR_TEST)

        # Console on top; the view's rectangle is transparent.
        glViewport(0, 0, w, h)
        glDisable(GL_DEPTH_TEST)
        overlay = self._console(frame, warp, t_start)
        data = pygame.image.tostring(overlay, "RGBA", True)
        glWindowPos2d(0, 0)
        glDrawPixels(w, h, GL_RGBA, GL_UNSIGNED_BYTE, data)
        glEnable(GL_DEPTH_TEST)
        if flip:
            pygame.display.flip()

    def save(self, path: str) -> None:
        """Save the frame just drawn to an image file (call before flipping)."""
        w, h = self.size
        data = glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE)
        pygame.image.save(pygame.image.fromstring(data, (w, h), "RGB", True), path)


SPEEDS = {"0.5": 0.5, "1": 1.0, "2": 2.0}


def run_window(loop, warp: float, size: tuple[int, int], fullscreen: bool = False,
               screenshot: Optional[str] = None, screenshot_t: Optional[float] = None,
               theme: str = "dark") -> None:
    """Run the demo in a window until closed (Esc or the close button).

    ``warp`` is the constant speed-up for presets without a per-mode table
    (``pass``). With ``screenshot``, jump the loop to sim time ``screenshot_t``
    (default: mid-pass), draw one frame, save it and exit.
    """
    from tools.demo.run_demo import DemoLoop  # local: run_demo imports this module lazily

    display = DemoDisplay(loop.config.spacecraft, size, fullscreen, theme=theme, preset=loop.preset.name)
    clock = pygame.time.Clock()

    if screenshot:
        target_t = loop.preset.pass_time_s if screenshot_t is None else screenshot_t
        frame = loop.advance(max(0.1, target_t - loop.physics.t))
        display.draw(frame, loop.warp(warp), loop.t_start, flip=False)
        display.save(screenshot)  # read the back buffer before the swap
        pygame.display.flip()
        pygame.quit()
        return

    shown_warp = loop.warp(warp)
    frame = loop.tick()
    try:
        while True:
            action = None
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    return
                if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    action = display.click(event.pos) or action
                elif event.type == pygame.KEYDOWN:
                    action = {
                        pygame.K_SPACE: ("pause", ""), pygame.K_r: ("restart", ""),
                        pygame.K_t: ("theme", "light" if display.theme.name == "dark" else "dark"),
                        pygame.K_1: ("preset", "normal"), pygame.K_2: ("preset", "detumble"), pygame.K_3: ("preset", "operational"),
                        pygame.K_LEFTBRACKET: ("speed", {"2": "1", "1": "0.5"}.get(display.speed.value, "0.5")),
                        pygame.K_RIGHTBRACKET: ("speed", {"0.5": "1", "1": "2"}.get(display.speed.value, "2")),
                    }.get(event.key, action)
            if action:
                kind, value = action
                if kind == "pause":
                    display.paused = not display.paused
                elif kind == "restart":
                    loop.reset()
                elif kind == "theme":
                    display.set_theme(value)
                elif kind == "speed":
                    display.speed.value = value
                elif kind == "preset" and value != loop.preset.name:
                    loop = DemoLoop(seed=loop.seed, preset=value)
                    display.preset.value = value
                    shown_warp = loop.warp(warp)

            # Ease between per-mode speeds so mode changes don't jump.
            target = loop.warp(warp) * SPEEDS[display.speed.value]
            shown_warp += (target - shown_warp) * 0.08
            if not display.paused:
                frame = loop.advance(shown_warp / FPS)
            display.draw(frame, shown_warp, loop.t_start)
            clock.tick(FPS)
    finally:
        pygame.quit()
