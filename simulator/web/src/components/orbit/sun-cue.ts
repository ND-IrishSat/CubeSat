// The "where is the sun" cue over the orbit view. OrbitScene calls update()
// every frame with the camera and the sun's world position:
//
//   - sun in view: only a small "Sun" label under the disc (the disc and glow
//     are drawn in the scene);
//   - sun in view but behind the Earth: the sun icon in its place, labeled
//     "Sun (behind Earth)";
//   - sun off-screen or behind the camera: a sun icon and an arrow pinned to
//     the view border at the point toward the sun, labeled "Sun".
//
// In eclipse the cue is dimmed and labeled "Sun (eclipse)". The element is a
// pointer-events: none overlay rendered by OrbitView; styles are in index.css
// (.sun-cue).

import { Vector3, type PerspectiveCamera } from "three";

/** Distance from the view border to the icon center, CSS px (leaves room for the arrow). */
const EDGE_MARGIN = 44;
/** Gap between the icon center and the label center on the edge cue, CSS px. */
const LABEL_GAP = 26;

/** Overlays the edge cue keeps clear of, and by how much (CSS px; fits the icon and a short label). */
const OBSTACLES = ".view-switch, .glyph";
const OBSTACLE_PAD = 60;

interface Rect {
  left: number;
  right: number;
  top: number;
  bottom: number;
}

export type SunCueState = "hidden" | "disc" | "occluded" | "edge";

/** True when the segment from `eye` to `target` passes through the Earth (unit sphere at the origin). */
function behindEarth(eye: Vector3, target: Vector3): boolean {
  const dx = target.x - eye.x;
  const dy = target.y - eye.y;
  const dz = target.z - eye.z;
  const len = Math.hypot(dx, dy, dz);
  if (len === 0) return false;
  const b = (eye.x * dx + eye.y * dy + eye.z * dz) / len;
  const c = eye.lengthSq() - 1;
  const disc = b * b - c;
  if (disc < 0) return false;
  const t = -b - Math.sqrt(disc);
  return t > 0 && t < len;
}

export class SunCue {
  private readonly el: HTMLElement | null;
  private readonly arrow: HTMLElement | null;
  private readonly label: HTMLElement | null;
  private readonly view = new Vector3();
  private state: SunCueState = "hidden";
  private eclipse: boolean | null = null;
  private text = "";
  private rects: Rect[] = [];
  private measuredAt = -Infinity;

  constructor(el: HTMLElement | null) {
    this.el = el;
    this.arrow = el?.querySelector<HTMLElement>("[data-part='arrow']") ?? null;
    this.label = el?.querySelector<HTMLElement>("[data-part='label']") ?? null;
    this.setState("hidden");
  }

  /** The current state, for tests and debugging. */
  get current(): SunCueState {
    return this.state;
  }

  /**
   * Place the cue. `sun` is the sun disc's world position, `discRadius` its
   * world radius, `width` / `height` the canvas size in CSS px. Call after the
   * camera is placed (this updates its world matrix).
   */
  update(camera: PerspectiveCamera, sun: Vector3, discRadius: number, width: number, height: number, show: boolean, eclipse: boolean): void {
    if (!this.el) return;
    if (!show || width <= 0 || height <= 0) return this.setState("hidden");
    if (eclipse !== this.eclipse) {
      this.eclipse = eclipse;
      this.el.dataset.eclipse = String(eclipse);
    }

    camera.updateMatrixWorld();
    const p = this.view.copy(sun).applyMatrix4(camera.matrixWorldInverse); // camera looks down -z
    const f = 1 / Math.tan((camera.fov * Math.PI) / 360);
    const halfW = width / 2;
    const halfH = height / 2;

    if (p.z < 0) {
      // In front: project to CSS px (y down) and see whether the disc center is inside the view.
      const depth = -p.z;
      const x = halfW + ((p.x * f) / camera.aspect / depth) * halfW;
      const y = halfH - ((p.y * f) / depth) * halfH;
      if (x >= 0 && x <= width && y >= 0 && y <= height) {
        // Behind the Earth (unit sphere at the origin), the disc is hidden: show the icon in its place.
        const hidden = behindEarth(camera.position, sun);
        const radius = hidden ? 14 : ((discRadius * f) / depth) * halfH;
        this.setState(hidden ? "occluded" : "disc");
        this.setText(eclipse, hidden);
        this.place(x, y);
        // Under the disc, or over it when that would run off the bottom.
        const under = y + radius + 24 <= height;
        if (this.label) this.label.style.transform = `translate(-50%, ${Math.round(under ? radius + 6 : -radius - 18)}px)`;
        return;
      }
    }

    // Off-screen or behind the camera. For a point in front the on-screen direction
    // from the center is proportional to (x, -y) in view space; using view space
    // directly (instead of the projection, which flips behind the camera) keeps
    // the direction right for points behind as well.
    let dx = p.x;
    let dy = -p.y;
    const n = Math.hypot(dx, dy);
    if (n < 1e-9) {
      dx = 0; // straight behind: point down
      dy = 1;
    } else {
      dx /= n;
      dy /= n;
    }
    const reachX = Math.max(halfW - EDGE_MARGIN, 0);
    const reachY = Math.max(halfH - EDGE_MARGIN, 0);
    const t = Math.min(Math.abs(dx) > 1e-6 ? reachX / Math.abs(dx) : Infinity, Math.abs(dy) > 1e-6 ? reachY / Math.abs(dy) : Infinity);
    let x = halfW + dx * t;
    let y = halfH + dy * t;
    // On the top or bottom border slide sideways out of the other overlays; on the left or right, up or down.
    const onHorizontal = Math.abs(Math.abs(y - halfH) - reachY) < 0.5;
    for (const r of this.obstacles()) {
      if (x < r.left || x > r.right || y < r.top || y > r.bottom) continue;
      if (onHorizontal) x = x - r.left < r.right - x && r.left > EDGE_MARGIN ? r.left : r.right;
      else y = y - r.top < r.bottom - y && r.top > EDGE_MARGIN ? r.top : r.bottom;
    }
    this.setState("edge");
    this.setText(eclipse, false);
    this.place(x, y);
    if (this.arrow) this.arrow.style.transform = `rotate(${Math.atan2(dy, dx)}rad)`;
    if (this.label) {
      // Keep the label inside the view: under the icon (over it on the bottom edge),
      // aligned to the icon's inner side on the left and right edges.
      const below = !(onHorizontal && y > halfH);
      const align = onHorizontal ? "-50%" : x < halfW ? "-14px" : "calc(-100% + 14px)";
      this.label.style.transform = `translate(${align}, ${below ? LABEL_GAP - 8 : -LABEL_GAP - 8}px)`;
    }
  }

  /**
   * The other overlays in the view (camera switch, attitude inset), in the
   * cue's coordinates and padded so the icon and label clear them. Re-measured
   * twice a second, not every frame.
   */
  private obstacles(): Rect[] {
    const now = performance.now();
    if (now - this.measuredAt < 500) return this.rects;
    this.measuredAt = now;
    const parent = this.el?.parentElement;
    if (!parent) return (this.rects = []);
    const base = parent.getBoundingClientRect();
    this.rects = [...parent.querySelectorAll<HTMLElement>(OBSTACLES)].map((node) => {
      const r = node.getBoundingClientRect();
      return {
        left: r.left - base.left - OBSTACLE_PAD,
        right: r.right - base.left + OBSTACLE_PAD,
        top: r.top - base.top - OBSTACLE_PAD,
        bottom: r.bottom - base.top + OBSTACLE_PAD,
      };
    });
    return this.rects;
  }

  private setText(eclipse: boolean, behind: boolean): void {
    const text = eclipse ? "Sun (eclipse)" : behind ? "Sun (behind Earth)" : "Sun";
    if (this.label && text !== this.text) this.label.textContent = this.text = text;
  }

  private place(x: number, y: number): void {
    if (this.el) this.el.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
  }

  private setState(state: SunCueState): void {
    if (state === this.state && this.el?.dataset.state === state) return;
    this.state = state;
    if (this.el) this.el.dataset.state = state;
  }
}
