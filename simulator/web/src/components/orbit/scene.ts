// The three.js scene behind OrbitView. It owns the renderer, the camera rig,
// and every object; React only hands it a canvas, the config, and a way to
// read the newest frame.
//
// Two cameras: "earth" circles the globe; "follow" rides a short way behind
// and above the spacecraft along its orbit, looking at it with the Earth in
// frame. Switching glides between them. Frames come from src/lib/playback.ts,
// already blended between stream frames for each animation frame (live or
// replay), so every render shows a fresh state and the motion stays smooth.
//
// Conventions (see src/lib/frames.ts): ECI (x, y, z) -> three (x, z, -y); one
// scene unit is one Earth radius; the Earth mesh has Greenwich on +X and is
// rotated about +Y by earth_angle; the spacecraft object uses body axes as its local
// axes and gets Q_M * conjugate(q).

import {
  AdditiveBlending,
  AmbientLight,
  BackSide,
  BufferGeometry,
  CanvasTexture,
  Color,
  DirectionalLight,
  Float32BufferAttribute,
  Group,
  Line,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  MeshPhongMaterial,
  PerspectiveCamera,
  Points,
  PointsMaterial,
  Quaternion,
  Scene,
  ShaderMaterial,
  SphereGeometry,
  Sprite,
  SpriteMaterial,
  SRGBColorSpace,
  TextureLoader,
  Vector3,
  WebGLRenderer,
  WireframeGeometry,
  type Object3D,
} from "three";
import type { SimConfig, SimFrame } from "@/lib/api";
import { attitudeToThree, eciMetersToScene, eciToThree, orbitRing } from "@/lib/frames";
import { cssVar } from "@/lib/theme";
import { clamp } from "@/lib/utils";
import { PointingOverlay, type PointingScale } from "./pointing";
import { buildBoxSpacecraft, disposeTree, loadGlbSpacecraft } from "./spacecraft";
import { SunCue } from "./sun-cue";

export type CameraMode = "earth" | "follow";

const IDENTITY = new Quaternion();

export interface OrbitSceneOptions {
  canvas: HTMLCanvasElement;
  /** The frame to draw at animation time `now`. */
  getFrame: (now: number) => SimFrame | null;
  /** Run a callback on every animation frame (the shared playback loop); returns a function that stops it. */
  onTick: (tick: (now: number) => void) => () => void;
  /** Changes whenever the run starts over (new scenario, restart, offline): the trail is cleared. */
  getEpoch: () => number;
  reducedMotion: () => boolean;
  /** The "where is the sun" overlay element (see sun-cue.ts); optional. */
  sunCue?: HTMLElement | null;
}

const RING_POINTS = 257;
const TRAIL_POINTS = 420;
const TRAIL_STEP = 0.012;
const ORBIT_DISTANCE = { min: 1.5, max: 12, start: 4.2 };
/** Render at most this often [ms] (60 fps) and at most this pixel ratio. */
export const MIN_FRAME_MS = 1000 / 60 - 1;
export const MAX_PIXEL_RATIO = 1.5;
/** Earth camera: how far above the spacecraft's latitude it sits [rad], and the distance it re-centers to. */
const EARTH_TRACK_ABOVE = 0.2;
const EARTH_TRACK_DISTANCE = 4.2;
/** Follow camera distance from the spacecraft, scene units. */
const FOLLOW_DISTANCE = { min: 0.07, max: 1.4, start: 0.2 };
/** Seconds to glide between the two cameras. */
const CAMERA_GLIDE_S = 0.9;
/** Spacecraft model scale, station marker scale, and beam lengths per camera. */
const MODE_LOOK: Record<CameraMode, PointingScale & { model: number; station: number }> = {
  earth: { model: 0.75, station: 1, comm: 0.42, gps: 0.16, sun: 0.34, sunTarget: 2.6, arrowRadius: 0.0032 },
  follow: { model: 0.6, station: 0.3, comm: 0.3, gps: 0.055, sun: 0.12, sunTarget: 1.2, arrowRadius: 0.0007 },
};
/**
 * The sun is drawn this far out along sun_eci (inside the star shell at 90),
 * as a crisp disc of radius SUN_DISC_RADIUS (about 1.2 degrees, so it reads at
 * the default zoom) inside a wide additive glow.
 */
const SUN_DISTANCE = 80;
const SUN_DISC_RADIUS = 1.7;
const SUN_GLOW_SIZE = 16;
/** Disc and glow opacity in eclipse (dimmed, still findable). */
const SUN_ECLIPSE_OPACITY = 0.35;
/**
 * Earth lighting. The day texture doubles as a faint self-lit map so the
 * continents still read on the night side; the sun and ambient terms are
 * lowered to match, so the day side does not wash out.
 */
const EARTH_NIGHT_GLOW = 0.42;
const SUN_INTENSITY = 2.5;
const AMBIENT_INTENSITY = 0.35;

const ATMOSPHERE_VERTEX = /* glsl */ `
  varying vec3 vNormal;
  void main() {
    vNormal = normalize(normalMatrix * normal);
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }`;
const ATMOSPHERE_FRAGMENT = /* glsl */ `
  uniform vec3 glow;
  varying vec3 vNormal;
  void main() {
    float rim = pow(max(0.0, 0.62 - dot(vNormal, vec3(0.0, 0.0, 1.0))), 2.6);
    gl_FragColor = vec4(glow, 1.0) * rim;
  }`;

/** Small deterministic generator so the star field is the same on every load. */
function seeded(seed: number): () => number {
  let s = seed;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

export class OrbitScene {
  /** False when the Earth texture could not be loaded and the graticule fallback is showing. */
  textureLoaded = false;

  private readonly options: OrbitSceneOptions;
  private readonly renderer: WebGLRenderer;
  private readonly scene = new Scene();
  private readonly camera = new PerspectiveCamera(38, 16 / 9, 0.01, 200);
  private readonly earthMaterial: MeshPhongMaterial;
  private readonly earth: Mesh;
  private readonly graticule: LineSegments;
  private readonly atmosphere: ShaderMaterial;
  private readonly stars: Points;
  private readonly sunLight: DirectionalLight;
  private readonly ambient: AmbientLight;
  private readonly sunSprite: Sprite;
  private readonly sunDisc: Sprite;
  private readonly sunCue: SunCue;
  private sunEclipse: boolean | null = null;
  private readonly ring: Line;
  private readonly trail: Line;
  private readonly station: Mesh;
  private readonly pointing = new PointingOverlay();
  private readonly spacecraft = new Group();
  private spacecraftModel: Object3D | null = null;
  private config: SimConfig | null = null;

  /** Trail positions and the sim time of each, oldest first. */
  private readonly trailPoints: Vector3[] = [];
  private readonly trailTimes: number[] = [];
  private lastFrame: SimFrame | null = null;
  private lastEpoch = -1;
  private lastScenario = "";
  private readonly sunDir = new Vector3(1, 0.25, 0.45).normalize();
  private readonly satNow = new Vector3();
  private readonly stationNow = new Vector3();
  private readonly satVel = new Vector3();

  private cameraMode: CameraMode = "earth";
  /** 0 = earth camera, 1 = follow camera; glides toward the selected mode. */
  private blend = 0;
  private followAz = 0.45;
  private followEl = 0.5;
  private followDistance = FOLLOW_DISTANCE.start;

  private az = 0.9;
  private el = 0.42;
  /** True once the user drags or zooms the Earth camera; until then it tracks the spacecraft. */
  private earthManual = false;
  private orbitDistance = ORBIT_DISTANCE.start;
  private readonly pointers = new Map<number, { x: number; y: number }>();
  private pinchStart = 0;

  private stopTick: (() => void) | null = null;
  private running = false;
  private disposed = false;
  private lastTime = 0;
  /** Canvas size in CSS px, from a ResizeObserver (reading it each frame would force a layout). */
  private width = 0;
  private height = 0;
  /** Something besides the frame and the camera changed (size, colors, model, texture): draw the next tick. */
  private needsRender = true;
  private renderedFrame: SimFrame | null | undefined = undefined;
  private readonly renderedPosition = new Vector3();
  private readonly renderedQuaternion = new Quaternion();
  /** Trail vertex count the colors were last written for. */
  private trailColored = -1;
  private readonly cleanup: (() => void)[] = [];

  constructor(options: OrbitSceneOptions) {
    this.options = options;
    const { canvas } = options;
    this.renderer = new WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, MAX_PIXEL_RATIO));

    // Lights. The sun direction is replaced by sun_eci as soon as frames arrive.
    this.sunLight = new DirectionalLight(0xffffff, SUN_INTENSITY);
    this.ambient = new AmbientLight(0xffffff, AMBIENT_INTENSITY);
    this.scene.add(this.sunLight, this.sunLight.target, this.ambient);

    // Earth: equirectangular texture with Greenwich at the texture center,
    // which three's sphere mapping puts on +X. rotation.y = earth_angle spins it.
    this.earthMaterial = new MeshPhongMaterial({ shininess: 14 });
    this.earth = new Mesh(new SphereGeometry(1, 96, 64), this.earthMaterial);
    this.graticule = new LineSegments(
      new WireframeGeometry(new SphereGeometry(1.003, 24, 12)),
      new LineBasicMaterial({ transparent: true, opacity: 0.22 }),
    );
    this.earth.add(this.graticule);
    this.scene.add(this.earth);
    new TextureLoader().load(
      `${import.meta.env.BASE_URL}textures/earth.jpg`,
      (texture) => {
        if (this.disposed) return texture.dispose();
        texture.colorSpace = SRGBColorSpace;
        texture.anisotropy = this.renderer.capabilities.getMaxAnisotropy();
        this.earthMaterial.map = texture;
        // The same texture, self-lit at low strength: landmasses on the night side.
        this.earthMaterial.emissiveMap = texture;
        this.earthMaterial.emissive.set("#ffffff");
        this.earthMaterial.emissiveIntensity = EARTH_NIGHT_GLOW;
        this.earthMaterial.needsUpdate = true;
        this.textureLoaded = true;
        this.refreshColors();
        this.needsRender = true;
      },
      undefined,
      () => {
        // Fallback: solid blue sphere with the graticule (already showing).
        console.warn("Earth texture missing (public/textures/earth.jpg); showing the plain globe.");
      },
    );

    // Soft atmosphere: additive rim glow on a slightly larger back-face shell.
    this.atmosphere = new ShaderMaterial({
      uniforms: { glow: { value: new Color() } },
      vertexShader: ATMOSPHERE_VERTEX,
      fragmentShader: ATMOSPHERE_FRAGMENT,
      side: BackSide,
      blending: AdditiveBlending,
      transparent: true,
      depthWrite: false,
    });
    this.scene.add(new Mesh(new SphereGeometry(1.13, 64, 48), this.atmosphere));

    // Stars.
    const random = seeded(1842);
    const starPositions: number[] = [];
    const starColors: number[] = [];
    const star = new Vector3();
    for (let i = 0; i < 1500; i++) {
      star.set(random() - 0.5, random() - 0.5, random() - 0.5);
      if (star.lengthSq() < 0.01) continue;
      star.normalize().multiplyScalar(90);
      starPositions.push(star.x, star.y, star.z);
      const brightness = 0.35 + 0.65 * random() ** 2;
      starColors.push(brightness, brightness, brightness);
    }
    const starGeometry = new BufferGeometry();
    starGeometry.setAttribute("position", new Float32BufferAttribute(starPositions, 3));
    starGeometry.setAttribute("color", new Float32BufferAttribute(starColors, 3));
    this.stars = new Points(starGeometry, new PointsMaterial({ size: 1.4 * this.renderer.getPixelRatio(), sizeAttenuation: false, vertexColors: true, transparent: true, opacity: 0.9, depthWrite: false }));
    this.scene.add(this.stars);

    // Sun: a crisp disc inside a wide glow, far along the sun direction. The
    // Earth still hides both when it is in the way. The overlay cue marks it
    // when it is out of view.
    this.sunSprite = new Sprite(new SpriteMaterial({ map: this.glowTexture(), blending: AdditiveBlending, transparent: true, depthWrite: false }));
    this.sunSprite.scale.setScalar(SUN_GLOW_SIZE);
    this.sunDisc = new Sprite(new SpriteMaterial({ map: this.discTexture(), transparent: true, depthWrite: false }));
    this.sunDisc.scale.setScalar(SUN_DISC_RADIUS * 2);
    this.sunDisc.renderOrder = 1;
    this.scene.add(this.sunSprite, this.sunDisc);
    this.sunCue = new SunCue(options.sunCue ?? null);

    // Predicted orbit ring and the trail of past positions.
    const ringGeometry = new BufferGeometry();
    ringGeometry.setAttribute("position", new Float32BufferAttribute(new Float32Array(RING_POINTS * 3), 3));
    this.ring = new Line(ringGeometry, new LineBasicMaterial({ transparent: true, opacity: 0.7 }));
    const trailGeometry = new BufferGeometry();
    // One extra vertex: the trail always ends at the spacecraft.
    trailGeometry.setAttribute("position", new Float32BufferAttribute(new Float32Array((TRAIL_POINTS + 1) * 3), 3));
    trailGeometry.setAttribute("color", new Float32BufferAttribute(new Float32Array((TRAIL_POINTS + 1) * 4), 4));
    trailGeometry.setDrawRange(0, 0);
    this.trail = new Line(trailGeometry, new LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false }));

    // Ground station. The line of sight to it is drawn by the pointing overlay.
    this.station = new Mesh(new SphereGeometry(0.012, 16, 12), new MeshBasicMaterial());
    this.scene.add(this.pointing.group);

    for (const object of [this.ring, this.trail, this.station, this.spacecraft]) {
      object.frustumCulled = false;
      object.visible = false;
      this.scene.add(object);
    }

    this.refreshColors();
    this.bindPointer(canvas);
    this.width = canvas.clientWidth;
    this.height = canvas.clientHeight;
    const resize = new ResizeObserver(([entry]) => {
      const box = entry.contentBoxSize?.[0];
      this.width = box ? box.inlineSize : entry.contentRect.width;
      this.height = box ? box.blockSize : entry.contentRect.height;
      this.needsRender = true;
    });
    resize.observe(canvas);
    this.cleanup.push(() => resize.disconnect());
    const onVisibility = () => (document.hidden ? this.stop() : this.start());
    document.addEventListener("visibilitychange", onVisibility);
    this.cleanup.push(() => document.removeEventListener("visibilitychange", onVisibility));
  }

  /** Build the spacecraft from the config; swap in the GLB model if one exists. */
  setConfig(config: SimConfig): void {
    if (this.config === config) return;
    this.config = config;
    this.pointing.setConfig(config.spacecraft);
    this.setSpacecraftModel(buildBoxSpacecraft(config.spacecraft));
    void loadGlbSpacecraft(config.spacecraft).then((model) => {
      if (model && !this.disposed && this.config === config) this.setSpacecraftModel(model);
    });
  }

  /** Re-read the colors that come from CSS variables (call on theme change). */
  refreshColors(): void {
    this.scene.background = new Color(cssVar("--screen"));
    this.sunLight.color.set(cssVar("--screen-sun"));
    this.ambient.color.set(cssVar("--screen-ambient"));
    this.earthMaterial.color.set(this.textureLoaded ? "#ffffff" : cssVar("--screen-earth"));
    this.earthMaterial.specular.set(this.textureLoaded ? "#1a2a44" : "#335588");
    this.graticule.visible = !this.textureLoaded;
    (this.graticule.material as LineBasicMaterial).color.set(cssVar("--screen-orbit"));
    (this.atmosphere.uniforms.glow.value as Color).set(cssVar("--screen-atmosphere"));
    (this.stars.material as PointsMaterial).color.set(cssVar("--screen-fg"));
    (this.sunSprite.material as SpriteMaterial).color.set(cssVar("--screen-sun"));
    (this.sunDisc.material as SpriteMaterial).color.set(cssVar("--screen-sun"));
    (this.ring.material as LineBasicMaterial).color.set(cssVar("--screen-orbit"));
    (this.trail.material as LineBasicMaterial).color.set(cssVar("--screen-accent"));
    (this.station.material as MeshBasicMaterial).color.set(cssVar("--screen-accent"));
    this.pointing.refreshColors();
    if (this.config && this.spacecraftModel?.userData.box) this.setSpacecraftModel(buildBoxSpacecraft(this.config.spacecraft));
    this.needsRender = true;
  }

  /** Pick the camera; the view glides there (at once with reduced motion). */
  setCameraMode(mode: CameraMode): void {
    this.cameraMode = mode;
    if (mode === "earth") this.earthManual = false; // choosing Earth re-centers on the spacecraft
    if (this.options.reducedMotion()) this.blend = mode === "follow" ? 1 : 0;
  }

  start(): void {
    if (this.running || this.disposed || document.hidden) return;
    this.running = true;
    this.lastTime = performance.now();
    this.needsRender = true;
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
    (this.sunSprite.material as SpriteMaterial).map?.dispose();
    (this.sunDisc.material as SpriteMaterial).map?.dispose();
    this.earthMaterial.map?.dispose();
    this.renderer.dispose();
  }

  // ---- internals ----

  private setSpacecraftModel(model: Object3D): void {
    if (this.spacecraftModel) {
      this.spacecraft.remove(this.spacecraftModel);
      disposeTree(this.spacecraftModel);
    }
    this.spacecraftModel = model;
    this.spacecraft.add(model);
    this.needsRender = true;
  }

  private glowTexture(): CanvasTexture {
    const canvas = document.createElement("canvas");
    canvas.width = canvas.height = 128;
    const ctx = canvas.getContext("2d");
    if (ctx) {
      const gradient = ctx.createRadialGradient(64, 64, 0, 64, 64, 64);
      gradient.addColorStop(0, "rgba(255,255,255,1)");
      gradient.addColorStop(0.12, "rgba(255,255,255,.9)");
      gradient.addColorStop(0.3, "rgba(255,255,255,.22)");
      gradient.addColorStop(1, "rgba(255,255,255,0)");
      ctx.fillStyle = gradient;
      ctx.fillRect(0, 0, 128, 128);
    }
    return new CanvasTexture(canvas);
  }

  /** A solid disc with a slightly darker limb and a soft antialiased edge. */
  private discTexture(): CanvasTexture {
    const canvas = document.createElement("canvas");
    canvas.width = canvas.height = 128;
    const ctx = canvas.getContext("2d");
    if (ctx) {
      const gradient = ctx.createRadialGradient(64, 64, 0, 64, 64, 62);
      gradient.addColorStop(0, "rgba(255,255,255,1)");
      gradient.addColorStop(0.75, "rgba(255,255,255,1)");
      gradient.addColorStop(0.95, "rgba(235,235,235,1)");
      gradient.addColorStop(1, "rgba(235,235,235,0)");
      ctx.fillStyle = gradient;
      ctx.beginPath();
      ctx.arc(64, 64, 62, 0, 2 * Math.PI);
      ctx.fill();
    }
    const texture = new CanvasTexture(canvas);
    texture.colorSpace = SRGBColorSpace;
    return texture;
  }

  private bindPointer(canvas: HTMLCanvasElement): void {
    const pinchSpan = () => {
      const [a, b] = [...this.pointers.values()];
      return Math.hypot(a.x - b.x, a.y - b.y);
    };
    const down = (e: PointerEvent) => {
      this.pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      canvas.setPointerCapture(e.pointerId);
      if (this.pointers.size === 2) this.pinchStart = pinchSpan();
    };
    const move = (e: PointerEvent) => {
      const previous = this.pointers.get(e.pointerId);
      if (!previous) return;
      if (this.pointers.size === 1) {
        const dx = (e.clientX - previous.x) * 0.006;
        const dy = (e.clientY - previous.y) * 0.006;
        if (this.cameraMode === "follow") {
          this.followAz -= dx;
          this.followEl = clamp(this.followEl + dy, -1.35, 1.45);
        } else {
          this.az += dx;
          this.el = clamp(this.el + dy, -1.3, 1.3);
          this.earthManual = true;
        }
      }
      this.pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (this.pointers.size === 2 && this.pinchStart > 0) {
        const span = pinchSpan();
        if (span > 0) this.zoom(this.pinchStart / span);
        this.pinchStart = span;
      }
    };
    const up = (e: PointerEvent) => {
      this.pointers.delete(e.pointerId);
      this.pinchStart = 0;
    };
    const wheel = (e: WheelEvent) => {
      e.preventDefault();
      this.zoom(Math.exp(clamp(e.deltaY, -120, 120) * 0.0015));
    };
    canvas.addEventListener("pointerdown", down);
    canvas.addEventListener("pointermove", move);
    canvas.addEventListener("pointerup", up);
    canvas.addEventListener("pointercancel", up);
    canvas.addEventListener("wheel", wheel, { passive: false });
    // Double-click: back to tracking the spacecraft at the default distance.
    const recenter = () => {
      if (this.cameraMode !== "earth") return;
      this.earthManual = false;
      this.orbitDistance = EARTH_TRACK_DISTANCE;
    };
    canvas.addEventListener("dblclick", recenter);
    this.cleanup.push(() => canvas.removeEventListener("dblclick", recenter));
    this.cleanup.push(() => {
      canvas.removeEventListener("pointerdown", down);
      canvas.removeEventListener("pointermove", move);
      canvas.removeEventListener("pointerup", up);
      canvas.removeEventListener("pointercancel", up);
      canvas.removeEventListener("wheel", wheel);
    });
  }

  private zoom(factor: number): void {
    if (this.cameraMode === "follow") this.followDistance = clamp(this.followDistance * factor, FOLLOW_DISTANCE.min, FOLLOW_DISTANCE.max);
    else {
      this.orbitDistance = clamp(this.orbitDistance * factor, ORBIT_DISTANCE.min, ORBIT_DISTANCE.max);
      this.earthManual = true;
    }
  }

  private applyFrame(frame: SimFrame | null): void {
    this.lastFrame = frame;
    for (const object of [this.ring, this.trail, this.station, this.spacecraft]) object.visible = frame !== null;
    if (!frame) {
      this.clearTrail();
      return;
    }

    // ECEF and ECI coincide at t = 0, so the Earth angle alone places the globe.
    this.earth.rotation.y = frame.earth_angle;
    eciToThree(frame.sun_eci, this.sunDir).normalize();

    eciMetersToScene(frame.r_eci, this.satNow);
    eciMetersToScene(frame.v_eci, this.satVel);
    this.spacecraft.position.copy(this.satNow);
    attitudeToThree(frame.q, this.spacecraft.quaternion);

    const ringPositions = this.ring.geometry.getAttribute("position");
    orbitRing(frame.r_eci, frame.v_eci, ringPositions.array as Float32Array);
    ringPositions.needsUpdate = true;

    // A restart or a new scenario: the old trail no longer applies. (Sim time
    // also goes back while replaying, which must keep the trail.)
    const epoch = this.options.getEpoch();
    if (epoch !== this.lastEpoch || frame.scenario !== this.lastScenario) this.clearTrail();
    this.lastEpoch = epoch;
    this.lastScenario = frame.scenario;
    this.updateTrail(frame.t);

    eciMetersToScene(frame.station_eci, this.stationNow);
    this.stationNow.multiplyScalar(1.002);
    this.station.position.copy(this.stationNow);
  }

  private readonly radial = new Vector3();
  private readonly along = new Vector3();
  private readonly cross = new Vector3();
  private readonly earthEye = new Vector3();
  private readonly followEye = new Vector3();
  private readonly look = new Vector3();
  private readonly up = new Vector3();
  private readonly glideAxis = new Vector3();
  private readonly glideTurn = new Quaternion();
  private readonly glideFull = new Quaternion();

  /** Place the camera for the current blend of the two rigs. */
  private placeCamera(): void {
    const s = this.blend * this.blend * (3 - 2 * this.blend); // smoothstep
    this.offset.set(Math.cos(this.el) * Math.cos(this.az), Math.sin(this.el), Math.cos(this.el) * Math.sin(this.az));
    this.earthEye.copy(this.offset).multiplyScalar(this.orbitDistance);
    if (s <= 0 || !this.lastFrame) {
      this.camera.up.set(0, 1, 0);
      this.camera.position.copy(this.earthEye);
      this.camera.lookAt(0, 0, 0);
      return;
    }

    // Local orbit frame at the spacecraft: radial (up), along-track, cross-track.
    this.radial.copy(this.satNow).normalize();
    this.along.copy(this.satVel).addScaledVector(this.radial, -this.satVel.dot(this.radial));
    if (this.along.lengthSq() < 1e-12) this.along.set(1, 0, 0).addScaledVector(this.radial, -this.radial.x);
    this.along.normalize();
    this.cross.crossVectors(this.along, this.radial);
    // Behind (-along) and above (+radial), turned by the drag angles.
    this.followEye
      .copy(this.along)
      .multiplyScalar(-Math.cos(this.followEl) * Math.cos(this.followAz))
      .addScaledVector(this.cross, Math.cos(this.followEl) * Math.sin(this.followAz))
      .addScaledVector(this.radial, Math.sin(this.followEl))
      .multiplyScalar(this.followDistance)
      .add(this.satNow);

    if (s >= 1) {
      this.camera.position.copy(this.followEye);
      this.look.copy(this.satNow);
      this.up.copy(this.radial);
    } else {
      // Glide: turn the direction and blend the distance, so the path stays outside the Earth.
      const ra = this.earthEye.length();
      const rb = this.followEye.length();
      const a = this.offset.copy(this.earthEye).divideScalar(ra);
      const b = this.glideAxis.copy(this.followEye).divideScalar(rb);
      this.glideFull.setFromUnitVectors(a, b);
      this.glideTurn.slerpQuaternions(IDENTITY, this.glideFull, s);
      this.camera.position.copy(a).applyQuaternion(this.glideTurn).multiplyScalar(ra + (rb - ra) * s);
      this.look.copy(this.satNow).multiplyScalar(s);
      this.up.set(0, 1, 0).lerp(this.radial, s);
      if (this.up.lengthSq() < 1e-6) this.up.copy(this.radial);
      this.up.normalize();
    }
    this.camera.up.copy(this.up);
    this.camera.lookAt(this.look);
  }

  private readonly scale: PointingScale & { model: number; station: number } = { ...MODE_LOOK.earth };

  /** Model scale and beam lengths for the current blend. */
  private lookForBlend(): PointingScale & { model: number; station: number } {
    const s = this.blend * this.blend * (3 - 2 * this.blend);
    const a = MODE_LOOK.earth;
    const b = MODE_LOOK.follow;
    const mix = (x: number, y: number) => x + (y - x) * s;
    this.scale.model = mix(a.model, b.model);
    this.scale.station = mix(a.station, b.station);
    this.scale.comm = mix(a.comm, b.comm);
    this.scale.gps = mix(a.gps, b.gps);
    this.scale.sun = mix(a.sun, b.sun);
    this.scale.sunTarget = mix(a.sunTarget, b.sunTarget);
    this.scale.arrowRadius = mix(a.arrowRadius, b.arrowRadius);
    return this.scale;
  }

  private clearTrail(): void {
    this.trailPoints.length = 0;
    this.trailTimes.length = 0;
    this.trail.geometry.setDrawRange(0, 0);
  }

  /**
   * Add the spacecraft position at sim time t to the trail when time moves
   * forward, then draw the part of the trail up to t (all of it while live;
   * while replaying, only what had been flown by then), ending at the spacecraft.
   */
  private updateTrail(t: number): void {
    const points = this.trailPoints;
    const times = this.trailTimes;
    if (points.length === 0 || t > times[times.length - 1]) {
      const last = points[points.length - 1];
      const moved = last ? last.distanceTo(this.satNow) : Infinity;
      if (last && moved > 1) this.clearTrail(); // a jump, not continuous motion
      if (points.length === 0 || moved >= TRAIL_STEP) {
        points.push(this.satNow.clone());
        times.push(t);
        if (points.length > TRAIL_POINTS) {
          points.shift();
          times.shift();
        }
      }
    }
    let count = points.length;
    while (count > 0 && times[count - 1] > t) count--;
    const positions = this.trail.geometry.getAttribute("position");
    const colors = this.trail.geometry.getAttribute("color");
    const total = count + 1;
    for (let i = 0; i < count; i++) positions.setXYZ(i, points[i].x, points[i].y, points[i].z);
    positions.setXYZ(count, this.satNow.x, this.satNow.y, this.satNow.z);
    // The fade only depends on the vertex count.
    if (total !== this.trailColored) {
      this.trailColored = total;
      for (let i = 0; i < total; i++) colors.setXYZW(i, 1, 1, 1, ((i + 1) / total) ** 1.5);
      colors.needsUpdate = true;
    }
    positions.needsUpdate = true;
    this.trail.geometry.setDrawRange(0, total);
  }

  private readonly offset = new Vector3();

  private tick = (now: number): void => {
    if (!this.running) return;
    // Cap the frame rate: high-refresh displays would otherwise draw 120 frames a
    // second while sim frames arrive at most 30 times a second, taking CPU the
    // simulator needs.
    if (now - this.lastTime < MIN_FRAME_MS) return;
    const dt = Math.min((now - this.lastTime) / 1000, 0.1);
    this.lastTime = now;
    const reduce = this.options.reducedMotion();

    const frame = this.options.getFrame(now);
    const frameChanged = frame !== this.lastFrame;
    if (frameChanged) this.applyFrame(frame);

    // Glide toward the selected camera.
    const goal = this.cameraMode === "follow" ? 1 : 0;
    if (reduce) this.blend = goal;
    else if (this.blend !== goal) this.blend = clamp(this.blend + Math.sign(goal - this.blend) * (dt / CAMERA_GLIDE_S), 0, 1);

    // Sun: light direction, the far disc and glow (dimmed in eclipse).
    const eclipse = this.lastFrame?.eclipse === true;
    if (eclipse !== this.sunEclipse) {
      this.sunEclipse = eclipse;
      (this.sunDisc.material as SpriteMaterial).opacity = eclipse ? SUN_ECLIPSE_OPACITY : 1;
      (this.sunSprite.material as SpriteMaterial).opacity = eclipse ? SUN_ECLIPSE_OPACITY : 1;
      this.needsRender = true;
    }
    this.sunLight.position.copy(this.sunDir).multiplyScalar(10);
    this.sunSprite.position.copy(this.sunDir).multiplyScalar(SUN_DISTANCE);
    this.sunDisc.position.copy(this.sunSprite.position);

    // Camera: until the user drags or zooms, the earth rig keeps the spacecraft's
    // side of the Earth in view (a little above it, so more of the ground shows).
    if (this.cameraMode === "earth" && !this.earthManual && this.lastFrame && this.pointers.size === 0) {
      const r = this.satNow;
      const len = r.length();
      if (len > 0) {
        const targetAz = Math.atan2(r.z, r.x);
        const targetEl = clamp(Math.asin(r.y / len) + EARTH_TRACK_ABOVE, -1.25, 1.25);
        const k = reduce ? 1 : 1 - Math.exp(-dt * 2.5);
        this.az += wrapAngle(targetAz - this.az) * k;
        this.el += (targetEl - this.el) * k;
      }
    }
    this.placeCamera();

    // Follow the canvas size and the device pixel ratio.
    const ratio = Math.min(window.devicePixelRatio, MAX_PIXEL_RATIO);
    if (this.renderer.getPixelRatio() !== ratio) {
      this.renderer.setPixelRatio(ratio);
      (this.stars.material as PointsMaterial).size = 1.4 * ratio;
      this.needsRender = true;
    }
    const { width, height } = this;
    const canvas = this.renderer.domElement;
    if (width > 0 && height > 0 && (canvas.width !== Math.floor(width * ratio) || canvas.height !== Math.floor(height * ratio))) {
      this.renderer.setSize(width, height, false);
      this.camera.aspect = width / height;
      this.camera.updateProjectionMatrix();
      this.pointing.setResolution(width, height);
      this.needsRender = true;
    }

    // Nothing moved (paused, camera settled): keep the last picture.
    if (
      !frameChanged &&
      !this.needsRender &&
      frame === this.renderedFrame &&
      this.camera.position.distanceToSquared(this.renderedPosition) < 1e-12 &&
      Math.abs(this.camera.quaternion.dot(this.renderedQuaternion)) > 1 - 1e-12
    )
      return;
    this.needsRender = false;
    this.renderedFrame = frame;
    this.renderedPosition.copy(this.camera.position);
    this.renderedQuaternion.copy(this.camera.quaternion);

    // Spacecraft size and what it points at.
    const look = this.lookForBlend();
    this.spacecraft.scale.setScalar(look.model);
    this.station.scale.setScalar(look.station);
    this.pointing.update(this.lastFrame, this.satNow, this.spacecraft.quaternion, this.stationNow, this.sunDir, look);
    this.sunCue.update(this.camera, this.sunDisc.position, SUN_DISC_RADIUS, width, height, this.lastFrame !== null, eclipse);

    this.renderer.render(this.scene, this.camera);
  };
}

/** Angle wrapped to [-pi, pi). */
function wrapAngle(a: number): number {
  return ((((a + Math.PI) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)) - Math.PI;
}
