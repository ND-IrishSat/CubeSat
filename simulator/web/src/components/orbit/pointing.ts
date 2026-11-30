// What the spacecraft is pointing at, drawn in world space around it:
//
//   - the comm patch beam (narrow gold cone), clipped where it meets the Earth
//     so its rim traces the footprint on the ground;
//   - the GPS patch field of view (wide sky-blue cone), brighter while the
//     receiver is locked, with a thin zenith ray;
//   - a ray toward the sun (yellow; gray and dashed in eclipse) and the
//     solar-panel normal as an arrow (ND bright blue); in sun point they lie
//     on top of each other. While the active mode aims at the sun (orient,
//     sun point, momentum dump) the ray is thicker, brighter, and much longer;
//   - the line of sight to the station while it is above the horizon: green
//     and solid while the station hears the spacecraft (downlink), gray and
//     dashed otherwise. There is no uplink.
//
// Everything is in scene units (Earth radii) and world axes; OrbitScene hands
// in the spacecraft position, its orientation, and lengths for the camera mode.

import {
  ConeGeometry,
  CylinderGeometry,
  DoubleSide,
  BufferGeometry,
  Float32BufferAttribute,
  Group,
  type InterleavedBuffer,
  type InterleavedBufferAttribute,
  Mesh,
  MeshBasicMaterial,
  Quaternion,
  Vector2,
  Vector3,
} from "three";
import { Line2 } from "three/examples/jsm/lines/Line2.js";
import { LineGeometry } from "three/examples/jsm/lines/LineGeometry.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import type { SimConfig, SimFrame } from "@/lib/api";
import { aimsAtSun } from "@/lib/reference";
import { cssVar } from "@/lib/theme";
import { disposeTree, unit } from "./spacecraft";

type Spacecraft = SimConfig["spacecraft"];

/** Lengths for one camera mode, scene units. */
export interface PointingScale {
  /** Comm beam length when it misses the Earth. */
  comm: number;
  /** GPS cone length. */
  gps: number;
  /** Sun ray length; the panel arrow is a little shorter so both show. */
  sun: number;
  /** Sun ray length while the active mode aims at the sun (it reaches toward the edge of the view). */
  sunTarget: number;
  /** Radius of the panel arrow shaft. */
  arrowRadius: number;
}

const SEGMENTS = 64;
/** Rays are traced against a sphere a hair above the surface so the footprint is not z-fighting the globe. */
const GROUND = 1.0015;
/** A comm beam that hits the ground is never drawn longer than this. */
const COMM_CAP = 0.6;
const Y = new Vector3(0, 1, 0);

/** Distance along a unit ray from p to the ground sphere, or null when it misses. */
function groundHit(p: Vector3, d: Vector3): number | null {
  const b = p.dot(d);
  const c = p.lengthSq() - GROUND * GROUND;
  const disc = b * b - c;
  if (disc < 0) return null;
  const t = -b - Math.sqrt(disc);
  return t > 0 ? t : null;
}

/** Two unit vectors perpendicular to `axis` and to each other. */
function basis(axis: Vector3, u: Vector3, w: Vector3): void {
  u.set(1, 0, 0);
  if (Math.abs(axis.x) > 0.9) u.set(0, 1, 0);
  u.addScaledVector(axis, -u.dot(axis)).normalize();
  w.crossVectors(axis, u);
}

/**
 * A screen-space-width line (1 px GL lines are too thin to read). Its GPU
 * buffers are made once and rewritten in place each frame: LineGeometry's
 * setPositions and computeLineDistances allocate new buffers (and new GL
 * buffers) on every call.
 */
class Ray {
  readonly line: Line2;
  readonly material: LineMaterial;
  private readonly geometry = new LineGeometry();
  private readonly buffer: Float32Array;
  /** Segment pairs (xyz xyz per segment) and the dash distances (d0 d1 per segment), as uploaded. */
  private readonly pairs: InterleavedBuffer;
  private readonly distances: InterleavedBuffer;

  constructor(points: number, width: number) {
    this.buffer = new Float32Array(points * 3);
    this.geometry.setPositions(this.buffer);
    this.material = new LineMaterial({ linewidth: width, transparent: true, depthWrite: false, worldUnits: false });
    this.line = new Line2(this.geometry, this.material);
    this.line.frustumCulled = false;
    this.line.computeLineDistances();
    this.pairs = (this.geometry.getAttribute("instanceStart") as InterleavedBufferAttribute).data;
    this.distances = (this.geometry.getAttribute("instanceDistanceStart") as InterleavedBufferAttribute).data;
  }

  get positions(): Float32Array {
    return this.buffer;
  }

  /** Push the buffer to the GPU; dashed lines also need their distances. */
  commit(): void {
    const src = this.buffer;
    const pairs = this.pairs.array as Float32Array;
    const segments = src.length / 3 - 1;
    for (let i = 0; i < segments; i++) {
      const a = i * 3;
      const o = i * 6;
      pairs[o] = src[a];
      pairs[o + 1] = src[a + 1];
      pairs[o + 2] = src[a + 2];
      pairs[o + 3] = src[a + 3];
      pairs[o + 4] = src[a + 4];
      pairs[o + 5] = src[a + 5];
    }
    this.pairs.needsUpdate = true;
    if (this.material.dashed) {
      const d = this.distances.array as Float32Array;
      let total = 0;
      for (let i = 0; i < segments; i++) {
        const a = i * 3;
        d[i * 2] = total;
        total += Math.hypot(src[a + 3] - src[a], src[a + 4] - src[a + 1], src[a + 5] - src[a + 2]);
        d[i * 2 + 1] = total;
      }
      this.distances.needsUpdate = true;
    }
    // Keeps the depth sort of transparent objects right (no allocation once made).
    this.geometry.computeBoundingBox();
    this.geometry.computeBoundingSphere();
  }

  segment(a: Vector3, b: Vector3): void {
    a.toArray(this.buffer, 0);
    b.toArray(this.buffer, 3);
    this.commit();
  }

  style(color: string, opacity: number, width: number, dashed = false, dash = 0.02): void {
    this.material.color.set(color);
    this.material.opacity = opacity;
    this.material.linewidth = width;
    if (this.material.dashed !== dashed) this.material.dashed = dashed;
    this.material.dashSize = dash;
    this.material.gapSize = dash * 0.8;
  }
}

/** A cone of directions from an apex: translucent surface, bright rim, and the axis. */
class Beam {
  readonly group = new Group();
  readonly rim = new Ray(SEGMENTS + 1, 2);
  readonly axisLine = new Ray(2, 1.5);
  private readonly surface: Mesh;
  private readonly surfaceMaterial = new MeshBasicMaterial({ transparent: true, depthWrite: false, side: DoubleSide });
  private readonly positions = new Float32Array((SEGMENTS + 2) * 3);
  private readonly u = new Vector3();
  private readonly w = new Vector3();
  private readonly dir = new Vector3();
  private readonly point = new Vector3();

  constructor() {
    const geometry = new BufferGeometry();
    geometry.setAttribute("position", new Float32BufferAttribute(this.positions, 3));
    const index: number[] = [];
    for (let i = 0; i < SEGMENTS; i++) index.push(0, i + 1, i + 2);
    geometry.setIndex(index);
    this.surface = new Mesh(geometry, this.surfaceMaterial);
    this.surface.frustumCulled = false;
    this.surface.renderOrder = 1;
    this.group.add(this.surface, this.rim.line, this.axisLine.line);
  }

  materials(): LineMaterial[] {
    return [this.rim.material, this.axisLine.material];
  }

  style(color: string, surfaceOpacity: number, rimOpacity: number): void {
    this.surfaceMaterial.color.set(color);
    this.surfaceMaterial.opacity = surfaceOpacity;
    this.rim.style(color, rimOpacity, 2);
    this.axisLine.style(color, Math.min(1, rimOpacity * 0.8), 1.5);
  }

  /**
   * Trace the cone from `apex` around unit `axis` with half-angle `half` (rad).
   * Each ray stops at the ground when it hits it (no farther than `cap`), else
   * at `reach`.
   */
  update(apex: Vector3, axis: Vector3, half: number, reach: number, cap: number): void {
    basis(axis, this.u, this.w);
    const c = Math.cos(half);
    const s = Math.sin(half);
    const length = (d: Vector3) => {
      const hit = groundHit(apex, d);
      return hit === null ? reach : Math.min(hit, cap);
    };
    apex.toArray(this.positions, 0);
    const rim = this.rim.positions;
    for (let i = 0; i <= SEGMENTS; i++) {
      const a = (i / SEGMENTS) * 2 * Math.PI;
      this.dir.copy(axis).multiplyScalar(c).addScaledVector(this.u, s * Math.cos(a)).addScaledVector(this.w, s * Math.sin(a));
      this.point.copy(apex).addScaledVector(this.dir, length(this.dir));
      this.point.toArray(this.positions, (i + 1) * 3);
      this.point.toArray(rim, i * 3);
    }
    this.surface.geometry.getAttribute("position").needsUpdate = true;
    this.rim.commit();
    this.point.copy(apex).addScaledVector(axis, length(axis));
    this.axisLine.segment(apex, this.point);
  }
}

/** The solar-panel normal: a solid arrow, unit length along +Y, scaled per frame. */
function buildArrow(material: MeshBasicMaterial): Group {
  const arrow = new Group();
  const shaft = new Mesh(new CylinderGeometry(1, 1, 0.8, 12), material);
  shaft.position.y = 0.4;
  const head = new Mesh(new ConeGeometry(2.6, 0.2, 16), material);
  head.position.y = 0.9;
  arrow.add(shaft, head);
  return arrow;
}

export class PointingOverlay {
  readonly group = new Group();
  private readonly comm = new Beam();
  private readonly gps = new Beam();
  private readonly zenith = new Ray(2, 1.5);
  private readonly sun = new Ray(2, 2.5);
  private readonly lineOfSight = new Ray(2, 2);
  private readonly arrowMaterial = new MeshBasicMaterial();
  private readonly arrow = buildArrow(this.arrowMaterial);
  private readonly lineMaterials: LineMaterial[];

  private commBody = new Vector3(0, 0, -1);
  private gpsBody = new Vector3(0, 0, 1);
  private panelBody = new Vector3(0, 0, 1);
  private commHalf = (10 * Math.PI) / 180;
  private gpsHalf = (45 * Math.PI) / 180;

  private readonly v = new Vector3();
  private readonly end = new Vector3();
  private readonly turn = new Quaternion();
  private readonly resolution = new Vector2(1, 1);
  private colors: Record<string, string> = {};
  private lastStyle = "";

  constructor() {
    this.group.add(this.comm.group, this.gps.group, this.zenith.line, this.sun.line, this.lineOfSight.line, this.arrow);
    this.lineMaterials = [...this.comm.materials(), ...this.gps.materials(), this.zenith.material, this.sun.material, this.lineOfSight.material];
    this.group.visible = false;
    this.refreshColors();
  }

  setConfig(spec: Spacecraft): void {
    this.commBody = unit(spec.comm_patch_normal_body);
    this.gpsBody = unit(spec.gps_patch_normal_body);
    this.panelBody = unit(spec.panel_normal_body);
    this.commHalf = ((spec.comm_half_beamwidth_deg ?? 10) * Math.PI) / 180;
    this.gpsHalf = ((spec.gps_half_fov_deg ?? 45) * Math.PI) / 180;
  }

  refreshColors(): void {
    const read = (name: string) => cssVar(name);
    this.colors = {
      comm: read("--beam-comm"),
      gps: read("--beam-gps"),
      zenith: read("--beam-zenith"),
      sun: read("--beam-sun"),
      sunTarget: read("--beam-sun-target"),
      panel: read("--beam-panel"),
      downlink: read("--beam-downlink"),
      idle: read("--beam-idle"),
    };
    this.arrowMaterial.color.set(this.colors.panel);
    this.lastStyle = "";
  }

  /** Line widths are in CSS pixels; the materials need the canvas size. */
  setResolution(width: number, height: number): void {
    if (this.resolution.x === width && this.resolution.y === height) return;
    this.resolution.set(width, height);
    for (const material of this.lineMaterials) material.resolution.copy(this.resolution);
  }

  /**
   * Redraw around the spacecraft at `sat` with world orientation `attitude`.
   * `station` is the station marker position (world).
   */
  update(frame: SimFrame | null, sat: Vector3, attitude: Quaternion, station: Vector3, sunDir: Vector3, scale: PointingScale): void {
    this.group.visible = frame !== null;
    if (!frame) return;
    const locked = frame.gps_locked === true;
    const downlink = frame.downlink === true;
    const eclipse = frame.eclipse === true;
    const sunTarget = aimsAtSun(frame);
    this.restyle(locked, downlink, eclipse, sunTarget);

    // Comm patch beam: reaches the ground when aimed at it, so the rim is the footprint.
    this.v.copy(this.commBody).applyQuaternion(attitude);
    this.comm.update(sat, this.v, this.commHalf, scale.comm, COMM_CAP);

    // GPS cone and the zenith ray (radially outward).
    this.v.copy(this.gpsBody).applyQuaternion(attitude);
    this.gps.update(sat, this.v, this.gpsHalf, scale.gps, scale.gps);
    this.v.copy(sat).normalize();
    this.end.copy(sat).addScaledVector(this.v, scale.gps * 1.45);
    this.zenith.segment(sat, this.end);

    // Sun ray and the panel normal.
    this.end.copy(sat).addScaledVector(sunDir, sunTarget ? scale.sunTarget : scale.sun);
    this.sun.segment(sat, this.end);
    this.v.copy(this.panelBody).applyQuaternion(attitude);
    this.turn.setFromUnitVectors(Y, this.v);
    this.arrow.position.copy(sat);
    this.arrow.quaternion.copy(this.turn);
    this.arrow.scale.set(scale.arrowRadius, scale.sun * 0.78, scale.arrowRadius);

    // Line of sight while the station is above the horizon.
    this.lineOfSight.line.visible = frame.station_visible;
    if (frame.station_visible) this.lineOfSight.segment(sat, station);
  }

  dispose(): void {
    disposeTree(this.group);
  }

  private restyle(locked: boolean, downlink: boolean, eclipse: boolean, sunTarget: boolean): void {
    const key = `${locked}${downlink}${eclipse}${sunTarget}`;
    if (key === this.lastStyle) return;
    this.lastStyle = key;
    const c = this.colors;
    this.comm.style(c.comm, downlink ? 0.3 : 0.2, 0.95);
    this.gps.style(c.gps, locked ? 0.2 : 0.09, locked ? 1 : 0.45);
    this.zenith.style(c.zenith, 0.95, 1.5);
    // Eclipse stays gray and dashed; the longer target ray gets longer dashes so it does not turn to dots.
    if (eclipse) this.sun.style(c.idle, sunTarget ? 0.75 : 0.6, sunTarget ? 2.5 : 1.5, true, sunTarget ? 0.03 : 0.012);
    else if (sunTarget) this.sun.style(c.sunTarget, 1, 5);
    else this.sun.style(c.sun, 1, 2.5);
    if (downlink) this.lineOfSight.style(c.downlink, 1, 2.5);
    else this.lineOfSight.style(c.idle, 0.75, 1.5, true, 0.014);
  }
}
