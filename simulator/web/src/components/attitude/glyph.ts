// The desired-attitude glyph: a small 3D drawing of the 2U satellite at
// q_target, with a faint ghost of the current attitude q so the gap between
// them can be seen. Transparent background. Both show the four deployed
// solar panels (same layout as the orbit view, see panelLayout()).
//
// The camera is fixed in inertial space on the sun side (it only follows the
// sun direction, which barely moves during a run), and the key light comes
// from the sun, so the panels' cell side is in view and lit while sun pointing.
//
// A small marker (a short ray and a dot) shows what the active mode points
// at: the sun (yellow) for sun point, momentum dump, and orient; the station
// (gold, like the comm-patch face) for ground point; zenith (sky blue, like the
// GPS-patch face) for GPS point.
//
// Same frame convention as the orbit view (src/lib/frames.ts): the body object
// gets Q_M * conjugate(q), so ECI z is up on screen.

import {
  AmbientLight,
  BoxGeometry,
  BufferGeometry,
  CanvasTexture,
  DirectionalLight,
  EdgesGeometry,
  Float32BufferAttribute,
  Group,
  Line,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  PerspectiveCamera,
  Quaternion,
  Scene,
  Sprite,
  SpriteMaterial,
  Vector3,
  WebGLRenderer,
  type Material,
} from "three";
import type { SimConfig, SimFrame } from "@/lib/api";
import { attitudeToThree, eciToThree } from "@/lib/frames";
import { pointingReference, type ReferenceKind } from "@/lib/reference";
import { cssVar } from "@/lib/theme";
import { disposeTree, facePlate, modelRadiusMeters, PANEL_THICKNESS_M, panelLayout, unit, type PanelPlacement } from "../orbit/spacecraft";

type Spacecraft = SimConfig["spacecraft"];

/** Distance from the body center to the farthest corner of the model (deployed panels included), scene units. */
const GLYPH_RADIUS = 1.2;
const EYE_DISTANCE = 6.2;
/** Skip a redraw while every part has turned less than this since the last one (|dot| of the quaternions: about 0.1 degree). */
const SAME_TURN = Math.cos(((0.1 * Math.PI) / 180) / 2);
/** Re-aim the camera only when the sun has moved more than this, rad. */
const SUN_STEP = (2 * Math.PI) / 180;
const Z_ECI = new Vector3(0, 0, 1);
const Y = new Vector3(0, 1, 0);
/** Marker ray from and to these radii, dot at MARKER_DOT; scene units. */
const MARKER_FROM = 1.22;
const MARKER_TO = 1.42;
const MARKER_DOT = 1.52;
const MARKER_COLOR: Record<ReferenceKind, string> = { sun: "--beam-sun", station: "--beam-comm", zenith: "--beam-gps" };

export interface GlyphOptions {
  canvas: HTMLCanvasElement;
  /** The frame to draw at animation time `now`. */
  getFrame: (now: number) => SimFrame | null;
  /** Run a callback on every animation frame (the shared playback loop); returns a function that stops it. */
  onTick: (tick: (now: number) => void) => () => void;
}

export class AttitudeGlyph {
  private readonly options: GlyphOptions;
  private readonly renderer: WebGLRenderer;
  private readonly scene = new Scene();
  private readonly camera = new PerspectiveCamera(30, 1, 0.1, 50);
  private readonly target = new Group();
  private readonly ghost = new Group();
  private readonly markers = new Map<ReferenceKind, Group>();
  private readonly markerDir = new Vector3();
  private readonly markerTurn = new Quaternion();
  private readonly key = new DirectionalLight(0xffffff, 2.6);
  private readonly sun = new Vector3(1, 0, 0);
  private readonly side = new Vector3();
  private readonly eye = new Vector3();
  private config: SimConfig | null = null;
  private lastFrame: SimFrame | null | undefined = undefined;
  private lastWidth = 0;
  private lastHeight = 0;
  private stopTick: (() => void) | null = null;
  /** Canvas size in CSS px, from a ResizeObserver (reading it each frame would force a layout). */
  private width = 0;
  private height = 0;
  private running = false;
  private disposed = false;
  private readonly cleanup: (() => void)[] = [];

  constructor(options: GlyphOptions) {
    this.options = options;
    this.renderer = new WebGLRenderer({ canvas: options.canvas, antialias: true, alpha: true });
    this.renderer.setClearColor(0x000000, 0);

    this.aimCamera(new Vector3(1, 0, 0));
    this.scene.add(new AmbientLight(0xffffff, 0.9), this.key, this.target, this.ghost);
    this.target.visible = false;
    this.ghost.visible = false;

    const canvas = options.canvas;
    this.width = canvas.clientWidth;
    this.height = canvas.clientHeight;
    const resize = new ResizeObserver(([entry]) => {
      const box = entry.contentBoxSize?.[0];
      this.width = box ? box.inlineSize : entry.contentRect.width;
      this.height = box ? box.blockSize : entry.contentRect.height;
    });
    resize.observe(canvas);
    this.cleanup.push(() => resize.disconnect());

    const onVisibility = () => (document.hidden ? this.stop() : this.start());
    document.addEventListener("visibilitychange", onVisibility);
    this.cleanup.push(() => document.removeEventListener("visibilitychange", onVisibility));
  }

  setConfig(config: SimConfig): void {
    if (this.config === config) return;
    this.config = config;
    this.rebuild();
  }

  /** Re-read the colors that come from CSS variables (call on theme change). */
  refreshColors(): void {
    this.rebuild();
  }

  start(): void {
    if (this.running || this.disposed || document.hidden) return;
    this.running = true;
    this.stopTick = this.options.onTick(this.tick);
  }

  stop(): void {
    this.running = false;
    this.stopTick?.();
    this.stopTick = null;
  }

  dispose(): void {
    this.stop();
    this.disposed = true;
    this.cleanup.forEach((fn) => fn());
    disposeTree(this.scene);
    this.renderer.dispose();
  }

  // ---- internals ----

  private rebuild(): void {
    if (!this.config) return;
    for (const group of [this.target, this.ghost]) {
      for (const child of [...group.children]) {
        group.remove(child);
        disposeTree(child);
      }
    }
    buildSolid(this.config.spacecraft, this.target);
    buildGhost(this.config.spacecraft, this.ghost);
    for (const marker of this.markers.values()) {
      this.scene.remove(marker);
      disposeTree(marker);
    }
    this.markers.clear();
    for (const kind of Object.keys(MARKER_COLOR) as ReferenceKind[]) {
      const marker = buildMarker(cssVar(MARKER_COLOR[kind]));
      marker.visible = false;
      this.markers.set(kind, marker);
      this.scene.add(marker);
    }
    this.lastFrame = undefined; // force a redraw
    this.drawn.force = true;
  }

  /** Place the eye on the sun side, a little ahead and above, and light from the sun. */
  private aimCamera(sunEci: Vector3): void {
    this.sun.copy(sunEci).normalize();
    this.side.crossVectors(Z_ECI, this.sun);
    if (this.side.lengthSq() < 1e-6) this.side.set(0, 1, 0);
    this.side.normalize();
    this.eye.copy(this.sun).addScaledVector(this.side, 0.75).addScaledVector(Z_ECI, 0.55).normalize();
    // ECI (x, y, z) -> three (x, z, -y).
    this.camera.position.set(this.eye.x, this.eye.z, -this.eye.y).multiplyScalar(EYE_DISTANCE);
    this.camera.lookAt(0, 0, 0);
    this.key.position.set(this.sun.x, this.sun.z, -this.sun.y).multiplyScalar(10);
  }

  private readonly sunNow = new Vector3();

  private lastDraw = 0;
  /** What the last redraw showed, so a still or barely moving attitude is not redrawn. */
  private drawn = { visible: "", force: true };
  private readonly drawnGhost = new Quaternion();
  private readonly drawnTarget = new Quaternion();
  private readonly drawnMarker = new Quaternion();

  private tick = (now: number): void => {
    if (!this.running) return;
    if (now - this.lastDraw < 1000 / 30 - 2) return; // the inset only needs 30 fps
    this.lastDraw = now;

    const ratio = Math.min(window.devicePixelRatio, 1.5);
    const { width, height } = this;
    if (width === 0 || height === 0) return;
    const resized = width !== this.lastWidth || height !== this.lastHeight || this.renderer.getPixelRatio() !== ratio;
    if (resized) {
      this.renderer.setPixelRatio(ratio);
      this.renderer.setSize(width, height, false);
      this.camera.aspect = width / height;
      this.camera.updateProjectionMatrix();
      this.lastWidth = width;
      this.lastHeight = height;
    }

    const frame = this.options.getFrame(now);
    if (frame === this.lastFrame && !resized) return;
    this.lastFrame = frame;

    const built = this.target.children.length > 0;
    this.ghost.visible = built && frame !== null;
    this.target.visible = built && frame !== null && frame.q_target !== null;
    if (frame) {
      this.sunNow.set(...frame.sun_eci);
      if (this.sunNow.lengthSq() > 0 && this.sunNow.normalize().angleTo(this.sun) > SUN_STEP) {
        this.aimCamera(this.sunNow);
        this.drawn.force = true;
      }
      attitudeToThree(frame.q, this.ghost.quaternion);
      if (frame.q_target) attitudeToThree(frame.q_target, this.target.quaternion);
    }
    const reference = pointingReference(frame);
    for (const [kind, marker] of this.markers) {
      marker.visible = reference?.kind === kind;
      if (!reference || reference.kind !== kind) continue;
      eciToThree(reference.dir, this.markerDir).normalize();
      marker.quaternion.copy(this.markerTurn.setFromUnitVectors(Y, this.markerDir));
    }
    const visible = `${this.ghost.visible}${this.target.visible}${reference?.kind ?? ""}`;
    const same = (a: Quaternion, b: Quaternion) => Math.abs(a.dot(b)) >= SAME_TURN;
    if (
      !resized &&
      !this.drawn.force &&
      visible === this.drawn.visible &&
      same(this.ghost.quaternion, this.drawnGhost) &&
      same(this.target.quaternion, this.drawnTarget) &&
      (!reference || same(this.markerTurn, this.drawnMarker))
    )
      return;
    this.drawn = { visible, force: false };
    this.drawnGhost.copy(this.ghost.quaternion);
    this.drawnTarget.copy(this.target.quaternion);
    if (reference) this.drawnMarker.copy(this.markerTurn);
    this.renderer.render(this.scene, this.camera);
  };
}

/** Body size and panel thickness in glyph units, scaled so the whole model (panels included) fits GLYPH_RADIUS. */
function glyphSize(spec: Spacecraft): { size: Vector3; thin: number; panel: number } {
  const scale = GLYPH_RADIUS / modelRadiusMeters(spec);
  const size = new Vector3(...spec.dimensions_m).multiplyScalar(scale);
  const long = Math.max(size.x, size.y, size.z);
  // Panels are drawn thicker than the real 3 mm so their edges read at inset size.
  return { size, thin: long * 0.02, panel: Math.max(PANEL_THICKNESS_M * scale, long * 0.03) };
}

/** One deployed panel as a mesh in body axes. */
function panelMesh(p: PanelPlacement, material: Material | Material[]): Mesh {
  const mesh = new Mesh(new BoxGeometry(p.width, p.length, p.thickness), material);
  mesh.position.copy(p.position);
  mesh.quaternion.copy(p.quaternion);
  return mesh;
}

/** The desired attitude: solid body, deployed panels with blue cells, comm-patch face gold, small GPS patch. */
function buildSolid(spec: Spacecraft, group: Group): void {
  const { size, thin, panel } = glyphSize(spec);
  const body = new Mesh(
    new BoxGeometry(size.x, size.y, size.z),
    new MeshStandardMaterial({ color: cssVar("--glyph-body"), metalness: 0.25, roughness: 0.55 }),
  );
  const edgeMaterial = new LineBasicMaterial({ color: cssVar("--glyph-edge"), transparent: true, opacity: 0.9 });
  const edges = new LineSegments(new EdgesGeometry(body.geometry), edgeMaterial);
  const patch = facePlate(
    unit(spec.comm_patch_normal_body),
    size,
    0.9,
    thin,
    new MeshStandardMaterial({ color: cssVar("--glyph-patch"), metalness: 0.45, roughness: 0.35, emissive: cssVar("--glyph-patch"), emissiveIntensity: 0.3 }),
  );
  const gps = facePlate(
    unit(spec.gps_patch_normal_body),
    size,
    0.45,
    thin * 2,
    new MeshStandardMaterial({ color: cssVar("--beam-gps"), metalness: 0.3, roughness: 0.4, emissive: cssVar("--beam-gps"), emissiveIntensity: 0.45 }),
    true,
  );
  group.add(body, edges, patch, gps);
  // Deployed panels: cells (+Z local) blue, back and edges aluminum, outlined like the body.
  const cells = new MeshStandardMaterial({ color: cssVar("--glyph-panel"), metalness: 0.3, roughness: 0.35, emissive: cssVar("--glyph-panel"), emissiveIntensity: 0.45 });
  const back = new MeshStandardMaterial({ color: cssVar("--array-back"), metalness: 0.35, roughness: 0.5 });
  const materials = [back, back, back, back, cells, back];
  for (const p of panelLayout(spec, size, panel)) {
    const mesh = panelMesh(p, materials);
    const outline = new LineSegments(new EdgesGeometry(mesh.geometry), edgeMaterial);
    outline.position.copy(mesh.position);
    outline.quaternion.copy(mesh.quaternion);
    group.add(mesh, outline);
  }
}

/** A soft round dot for the reference markers. */
function glowDot(): CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 64;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    const gradient = ctx.createRadialGradient(32, 32, 0, 32, 32, 32);
    gradient.addColorStop(0, "rgba(255,255,255,1)");
    gradient.addColorStop(0.45, "rgba(255,255,255,1)");
    gradient.addColorStop(0.6, "rgba(255,255,255,.35)");
    gradient.addColorStop(1, "rgba(255,255,255,0)");
    ctx.fillStyle = gradient;
    ctx.fillRect(0, 0, 64, 64);
  }
  return new CanvasTexture(canvas);
}

/** Reference marker along local +Y: a short ray off the body and a dot. */
function buildMarker(color: string): Group {
  const marker = new Group();
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new Float32BufferAttribute([0, MARKER_FROM, 0, 0, MARKER_TO, 0], 3));
  marker.add(new Line(geometry, new LineBasicMaterial({ color, transparent: true, opacity: 0.85 })));
  const sprite = new Sprite(new SpriteMaterial({ map: glowDot(), color, transparent: true, depthWrite: false }));
  sprite.position.y = MARKER_DOT;
  sprite.scale.setScalar(0.24);
  marker.add(sprite);
  return marker;
}

/** The current attitude: an outline drawn over everything, with faint face tints. */
function buildGhost(spec: Spacecraft, group: Group): void {
  const { size, panel } = glyphSize(spec);
  const faint = (color: string): Material =>
    new MeshBasicMaterial({ color, transparent: true, opacity: 0.3, depthWrite: false });
  const lineMaterial = new LineBasicMaterial({ color: cssVar("--glyph-ghost"), transparent: true, opacity: 0.6, depthTest: false, depthWrite: false });
  const outlineOf = (geometry: BufferGeometry): LineSegments => {
    const outline = new LineSegments(new EdgesGeometry(geometry), lineMaterial);
    geometry.dispose();
    outline.renderOrder = 2;
    return outline;
  };
  const outline = outlineOf(new BoxGeometry(size.x, size.y, size.z));
  const patch = facePlate(unit(spec.comm_patch_normal_body), size, 0.9, 0.001, faint(cssVar("--glyph-patch")));
  const gps = facePlate(unit(spec.gps_patch_normal_body), size, 0.45, 0.001, faint(cssVar("--beam-gps")), true);
  patch.renderOrder = gps.renderOrder = 1;
  group.add(outline, patch, gps);
  // Deployed panels: outline plus a faint blue tint on the cell side.
  const tint = faint(cssVar("--glyph-panel"));
  for (const p of panelLayout(spec, size, panel)) {
    const panelOutline = outlineOf(new BoxGeometry(p.width, p.length, p.thickness));
    panelOutline.position.copy(p.position);
    panelOutline.quaternion.copy(p.quaternion);
    const cells = panelMesh({ ...p, thickness: 0.001 }, tint);
    cells.renderOrder = 1;
    group.add(panelOutline, cells);
  }
}
