"""Banquet demo: pygame/OpenGL window that draws each ``Frame`` from the loop.

Purpose:  Show the satellite turning (true attitude, plus a faint outline of
          the target attitude), sun and station arrows, the active mode, and
          per-wheel speed and torque.
Inputs:   ``tools/demo/run_demo.DemoLoop`` frames, speed-up, window size.
Outputs:  A window (or one saved screenshot).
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
    GL_BLEND, GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST, GL_LINE_LOOP, GL_LINES,
    GL_MODELVIEW, GL_ONE_MINUS_SRC_ALPHA, GL_PROJECTION, GL_QUADS, GL_RGB, GL_RGBA,
    GL_SRC_ALPHA, GL_UNSIGNED_BYTE, glBegin, glBlendFunc, glClear, glClearColor,
    glColor4f, glDisable, glDrawPixels, glEnable, glEnd, glLineWidth, glLoadIdentity,
    glMatrixMode, glOrtho, glReadPixels, glVertex2f, glVertex3fv, glViewport, glWindowPos2d,
)
from OpenGL.GLU import gluLookAt, gluPerspective

from cloversat.datatypes.command_types import SubMode
from cloversat.datatypes.vector_types import Quat

from tools.analysis.visualizer import Draw, rotate_points_by_quaternion

# ---- Look (placeholders, tweak freely) ----
FPS = 25  # same as the 2024 visualizer
BACKGROUND = (0.02, 0.03, 0.08)
CAMERA_EYE = np.array([6.0, -7.0, 4.0])
VIEW_SCALE = 10.0  # 1 m of satellite = 10 view units (2U box -> 1 x 1 x 2.27)
WHEEL_BAR_RPM = 1000.0  # bar full scale; demo speeds stay well under the 5310 RPM limit
ON_TARGET_DEG = 5.0  # "ON TARGET" below this (the error includes sensor noise and free roll)
COLORS = {
    "body": (0.55, 0.58, 0.62, 1.0),
    "panel": (0.10, 0.22, 0.62, 1.0),
    "patch": (0.85, 0.65, 0.15, 1.0),
    "edge": (0.95, 0.95, 0.95, 1.0),
    "target": (0.30, 0.90, 1.00, 0.9),
    "sun": (1.00, 0.85, 0.20, 1.0),
    "station_on": (0.30, 1.00, 0.40, 1.0),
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
    if frame.submode is SubMode.GROUND_POINT:
        mode, aim = "GROUND POINT", f"Comm patch -> station: {np.degrees(frame.patch_station_angle_rad):5.2f} deg"
    else:
        mode, aim = "SUN POINT", f"Solar panel -> sun:    {np.degrees(frame.panel_sun_angle_rad):5.2f} deg"
    station = "in view" if frame.station_visible else "below horizon"
    error_deg = np.degrees(frame.pointing_error_rad)
    status = "ON TARGET" if error_deg < ON_TARGET_DEG else "TURNING TO TARGET"
    return [
        "CloverSat",
        f"Mode: {mode}",
        f"Satellite vs target: {error_deg:5.1f} deg  ({status})",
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
    """The demo window."""

    def __init__(self, spacecraft, size: tuple[int, int] = (1280, 720), fullscreen: bool = False) -> None:
        pygame.init()
        flags = pygame.DOUBLEBUF | pygame.OPENGL | (pygame.FULLSCREEN if fullscreen else 0)
        pygame.display.set_mode(size, flags)
        pygame.display.set_caption("CloverSat banquet demo")
        self.size = pygame.display.get_surface().get_size()
        self.fonts = {"big": pygame.font.SysFont(None, 40), "small": pygame.font.SysFont(None, 26)}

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

        glEnable(GL_DEPTH_TEST)
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        glClearColor(*BACKGROUND, 1.0)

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

    def _text(self, x: int, y: int, text: str, font: str = "small", color=None) -> None:
        surf = self.fonts[font].render(text, True, color or COLORS["text"])
        data = pygame.image.tostring(surf, "RGBA", True)
        glWindowPos2d(x, self.size[1] - y - surf.get_height())
        glDrawPixels(surf.get_width(), surf.get_height(), GL_RGBA, GL_UNSIGNED_BYTE, data)

    def _draw_overlay(self, frame, warp: float, t_start: float) -> None:
        w, h = self.size
        glDisable(GL_DEPTH_TEST)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        glOrtho(0, w, h, 0, -1, 1)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()

        lines = hud_lines(frame, warp, t_start)
        self._text(24, 20, lines[0], "big", COLORS["accent"])
        for i, line in enumerate(lines[1:]):
            self._text(24, 70 + 30 * i, line)

        # Wheel bars, bottom left.
        x0, y0, half, bar_h = 150, h - 150, 220, 18
        self._text(24, y0 - 40, f"Reaction wheels (bar = +/-{WHEEL_BAR_RPM:.0f} RPM, limit 5310 RPM)")
        for i, (speed, torque) in enumerate(zip(frame.wheel_speeds, frame.wheel_torques)):
            y = y0 + 34 * i
            fill, rgb = wheel_bar(speed, self.max_wheel_speed)
            glColor4f(0.25, 0.25, 0.3, 1.0)
            glBegin(GL_QUADS)
            for vx, vy in ((x0 - half, y), (x0 + half, y), (x0 + half, y + bar_h), (x0 - half, y + bar_h)):
                glVertex2f(vx + half, vy)
            glEnd()
            glColor4f(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, 1.0)
            left, right = sorted((x0 + half, x0 + half + fill * half))
            glBegin(GL_QUADS)
            for vx, vy in ((left, y), (right, y), (right, y + bar_h), (left, y + bar_h)):
                glVertex2f(vx, vy)
            glEnd()
            rpm = speed * 60.0 / (2.0 * np.pi)
            self._text(24, y, f"Wheel {'XYZ'[i] if i < 3 else i + 1}")
            self._text(x0 + 2 * half + 16, y, f"{rpm:6.0f} RPM   {torque * 1e3:+.2f} mN*m")

        self._draw_key(w - 380, 24)
        glEnable(GL_DEPTH_TEST)

    def _draw_key(self, x: int, y: int) -> None:
        """Colour key, top right: one swatch and label per thing drawn in 3D."""
        self._text(x, y, "Key", "small", COLORS["accent"])
        # The two box outlines first, drawn as hollow squares like on the 3D view.
        boxes = [
            (COLORS["edge"], "Solid box = the satellite now"),
            (COLORS["target"][:3] + (1.0,), "Cyan outline = where it is turning to"),
        ]
        for i, (color, label) in enumerate(boxes):
            row_y = y + 34 + 28 * i
            glLineWidth(2.5)
            glColor4f(*color)
            glBegin(GL_LINE_LOOP)
            for vx, vy in ((x + 8, row_y + 1), (x + 26, row_y + 1), (x + 26, row_y + 17), (x + 8, row_y + 17)):
                glVertex2f(vx, vy)
            glEnd()
            self._text(x + 46, row_y, label)
        y += 28 * len(boxes)

        rows = [
            (COLORS["sun"], "Sun direction"),
            (COLORS["station_on"], "Ground station (grey = out of view)"),
            (COLORS["panel_arrow"], "Solar panel facing"),
            (COLORS["patch_arrow"], "Comm antenna facing"),
            (COLORS["axes"][0][:3] + (1.0,), "Satellite x axis"),
            (COLORS["axes"][1][:3] + (1.0,), "Satellite y axis"),
            (COLORS["axes"][2][:3] + (1.0,), "Satellite z axis"),
        ]
        for i, (color, label) in enumerate(rows):
            row_y = y + 34 + 28 * i
            glColor4f(*color)
            glBegin(GL_QUADS)
            for vx, vy in ((x, row_y + 6), (x + 34, row_y + 6), (x + 34, row_y + 12), (x, row_y + 12)):
                glVertex2f(vx, vy)
            glEnd()
            self._text(x + 46, row_y, label)

    def draw(self, frame, warp: float, t_start: float, flip: bool = True) -> None:
        """Render one frame and (by default) flip the window."""
        w, h = self.size
        glViewport(0, 0, w, h)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(40.0, w / h, 0.1, 100.0)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        gluLookAt(*CAMERA_EYE, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)

        self._draw_arrows(frame)
        self._draw_satellite(frame)
        self._draw_overlay(frame, warp, t_start)
        if flip:
            pygame.display.flip()

    def save(self, path: str) -> None:
        """Save the frame just drawn to an image file (call before flipping)."""
        w, h = self.size
        data = glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE)
        pygame.image.save(pygame.image.fromstring(data, (w, h), "RGB", True), path)


def run_window(loop, warp: float, size: tuple[int, int], fullscreen: bool = False,
               screenshot: Optional[str] = None, screenshot_t: Optional[float] = None) -> None:
    """Run the demo in a window until closed (Esc or the close button).

    With ``screenshot``, jump the loop to sim time ``screenshot_t`` (default:
    mid-pass), draw one frame, save it and exit.
    """
    display = DemoDisplay(loop.config.spacecraft, size, fullscreen)
    clock = pygame.time.Clock()

    if screenshot:
        target_t = 600.0 if screenshot_t is None else screenshot_t
        frame = loop.advance(max(0.1, target_t - loop.physics.t))
        display.draw(frame, warp, loop.t_start, flip=False)
        display.save(screenshot)  # read the back buffer before the swap
        pygame.display.flip()
        pygame.quit()
        return

    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    return
            frame = loop.advance(warp / FPS)
            display.draw(frame, warp, loop.t_start)
            clock.tick(FPS)
    finally:
        pygame.quit()
