// The spacecraft model. Built in body axes: body +X, +Y, +Z are the object's
// local +X, +Y, +Z, so OrbitScene only has to set one quaternion per frame.

import {
  ArrowHelper,
  BoxGeometry,
  CanvasTexture,
  Group,
  Material,
  Matrix4,
  Mesh,
  MeshStandardMaterial,
  Quaternion,
  SRGBColorSpace,
  Texture,
  Vector3,
  type Object3D,
} from "three";
import type { SimConfig, Vec3 } from "@/lib/api";
import { cssVar } from "@/lib/theme";

type Spacecraft = SimConfig["spacecraft"];

/**
 * Drawn length of the longest side, in scene units (Earth radii). The real
 * 2U body would be far below one pixel at orbit scale, so it is enlarged.
 */
export const SPACECRAFT_LENGTH = 0.035;
const Z = new Vector3(0, 0, 1);

/** Scene units per meter for the enlarged model. */
export function spacecraftScale(spec: Spacecraft): number {
  return SPACECRAFT_LENGTH / Math.max(...spec.dimensions_m);
}

/** Extent of the box along a direction (exact for axis-aligned directions). */
export function extent(dir: Vector3, size: Vector3): number {
  return Math.abs(dir.x) * size.x + Math.abs(dir.y) * size.y + Math.abs(dir.z) * size.z;
}

export function unit(v: Readonly<Vec3>): Vector3 {
  const out = new Vector3(v[0], v[1], v[2]);
  return out.lengthSq() > 0 ? out.normalize() : out.set(0, 0, 1);
}

/** A thin plate lying on the face whose outward normal is `normal`. */
export function facePlate(normal: Vector3, size: Vector3, fill: number, thickness: number, material: Material, square = false): Mesh {
  const turn = new Quaternion().setFromUnitVectors(Z, normal);
  let w = extent(new Vector3(1, 0, 0).applyQuaternion(turn), size) * fill;
  let h = extent(new Vector3(0, 1, 0).applyQuaternion(turn), size) * fill;
  if (square) w = h = Math.min(w, h);
  const plate = new Mesh(new BoxGeometry(w, h, thickness), material);
  plate.quaternion.copy(turn);
  plate.position.copy(normal).multiplyScalar(extent(normal, size) / 2 + thickness / 2);
  return plate;
}

/* ==========================================================================
   DEPLOYED SOLAR PANELS (placeholder layout until the team confirms it)
   Four panels, each the size of the long side face it folds down against,
   hinged at the four edges of the face whose outward normal is
   panel_normal_body and folded out flat into that face's plane, cells facing
   along the normal. The layout is derived from panel_normal_body and
   dimensions_m only, so a new normal moves the panels with it.
   ========================================================================== */

/** Real panel thickness, m. */
export const PANEL_THICKNESS_M = 0.003;

export interface PanelPlacement {
  /** Panel center, in the units of `size`. */
  position: Vector3;
  /** Turns the panel's local frame into body axes: local +X along the hinge, +Y outward, +Z the cell normal. */
  quaternion: Quaternion;
  /** Along the hinge (the hinge edge length of the end face). */
  width: number;
  /** Outward from the hinge (the body's length along the normal). */
  length: number;
  thickness: number;
}

/** The body axis closest to `v` (the layout assumes an axis-aligned panel normal). */
function snapToAxis(v: Vector3): Vector3 {
  const a = [Math.abs(v.x), Math.abs(v.y), Math.abs(v.z)];
  const i = a.indexOf(Math.max(...a));
  const out = new Vector3();
  out.setComponent(i, Math.sign(v.getComponent(i)) || 1);
  return out;
}

/** Where the four deployed panels sit, for a body of `size` (any units). */
export function panelLayout(spec: Spacecraft, size: Vector3, thickness: number): PanelPlacement[] {
  const n = snapToAxis(unit(spec.panel_normal_body));
  const length = extent(n, size);
  const half = length / 2;
  const basis = new Matrix4();
  const out: PanelPlacement[] = [];
  for (let i = 0; i < 3; i++) {
    if (n.getComponent(i) !== 0) continue;
    for (const sign of [1, -1]) {
      const u = new Vector3().setComponent(i, sign); // outward from the hinge
      const w = new Vector3().crossVectors(u, n); // along the hinge; (w, u, n) is right-handed
      const position = n
        .clone()
        .multiplyScalar(half + thickness / 2)
        .addScaledVector(u, extent(u, size) / 2 + length / 2);
      const quaternion = new Quaternion().setFromRotationMatrix(basis.makeBasis(w, u, n));
      out.push({ position, quaternion, width: extent(w, size), length, thickness });
    }
  }
  return out;
}

/** How far the model (body plus deployed panels) reaches along a body axis, in the units of `size`. */
export function modelReach(spec: Spacecraft, dir: Vector3, size: Vector3, thickness: number): number {
  let reach = extent(dir, size) / 2;
  for (const p of panelLayout(spec, size, thickness)) {
    const tip = p.position.dot(dir) + (p.length / 2) * Math.abs(new Vector3(0, 1, 0).applyQuaternion(p.quaternion).dot(dir));
    reach = Math.max(reach, tip);
  }
  return reach;
}

/** Distance from the body center to the farthest corner of the model, in meters. */
export function modelRadiusMeters(spec: Spacecraft): number {
  const size = new Vector3(...spec.dimensions_m);
  let radius = size.length() / 2;
  for (const p of panelLayout(spec, size, PANEL_THICKNESS_M)) {
    for (const sx of [-1, 1])
      for (const sy of [-1, 1]) {
        const corner = new Vector3((sx * p.width) / 2, (sy * p.length) / 2, p.thickness / 2).applyQuaternion(p.quaternion).add(p.position);
        radius = Math.max(radius, corner.length());
      }
  }
  return radius;
}

/** Solar cell side: a light frame rim around a grid of ND bright blue cells (2 across, 5 along). */
function solarTexture(): Texture {
  const canvas = document.createElement("canvas");
  const W = 128;
  const H = 288; // about the 0.10 x 0.227 m panel aspect
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    ctx.fillStyle = cssVar("--array-frame");
    ctx.fillRect(0, 0, W, H);
    const rim = 6;
    const gap = 3;
    const cols = 2;
    const rows = 5;
    const cw = (W - 2 * rim - (cols - 1) * gap) / cols;
    const ch = (H - 2 * rim - (rows - 1) * gap) / rows;
    for (let c = 0; c < cols; c++)
      for (let r = 0; r < rows; r++) {
        const x = rim + c * (cw + gap);
        const y = rim + r * (ch + gap);
        ctx.fillStyle = cssVar("--array-cell");
        ctx.fillRect(x, y, cw, ch);
        // Fine bus-bar lines across each cell.
        ctx.strokeStyle = cssVar("--array-grid");
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let k = 1; k < 4; k++) {
          ctx.moveTo(x, y + (k * ch) / 4);
          ctx.lineTo(x + cw, y + (k * ch) / 4);
        }
        ctx.moveTo(x + cw / 2, y);
        ctx.lineTo(x + cw / 2, y + ch);
        ctx.stroke();
      }
  }
  const texture = new CanvasTexture(canvas);
  texture.colorSpace = SRGBColorSpace;
  texture.anisotropy = 4;
  return texture;
}

/** The four deployed panels: cell side textured, aluminum back, thin frame edges. */
function buildPanels(spec: Spacecraft, size: Vector3, thickness: number): Group {
  const panels = new Group();
  const cells = new MeshStandardMaterial({ map: solarTexture(), metalness: 0.45, roughness: 0.3, emissive: cssVar("--array-cell"), emissiveIntensity: 0.35 });
  const back = new MeshStandardMaterial({ color: cssVar("--array-back"), metalness: 0.55, roughness: 0.45, emissive: cssVar("--array-back"), emissiveIntensity: 0.2 });
  const frame = new MeshStandardMaterial({ color: cssVar("--array-frame"), metalness: 0.6, roughness: 0.4 });
  // BoxGeometry material order: +x, -x, +y, -y, +z (cells), -z (back).
  const materials = [frame, frame, frame, frame, cells, back];
  for (const p of panelLayout(spec, size, thickness)) {
    const mesh = new Mesh(new BoxGeometry(p.width, p.length, p.thickness), materials);
    mesh.position.copy(p.position);
    mesh.quaternion.copy(p.quaternion);
    panels.add(mesh);
  }
  return panels;
}

/**
 * Body axes (X, Y, Z arrows), in body axes. The beams are drawn by PointingOverlay.
 * `reach` is how far the model extends along an axis, so an arrow clears the panels.
 */
function buildGuides(size: Vector3, reach: (dir: Vector3) => number = (dir) => extent(dir, size) / 2): Group {
  const guides = new Group();
  const axes: [Vector3, string][] = [
    [new Vector3(1, 0, 0), cssVar("--axis-x")],
    [new Vector3(0, 1, 0), cssVar("--axis-y")],
    [new Vector3(0, 0, 1), cssVar("--axis-z")],
  ];
  for (const [dir, color] of axes) {
    const length = reach(dir) + SPACECRAFT_LENGTH * 0.45;
    guides.add(new ArrowHelper(dir, new Vector3(), length, color, SPACECRAFT_LENGTH * 0.14, SPACECRAFT_LENGTH * 0.07));
  }
  return guides;
}

/** The default model: a box from config.spacecraft.dimensions_m with marked faces and the deployed panels. */
export function buildBoxSpacecraft(spec: Spacecraft): Group {
  const scale = spacecraftScale(spec);
  const size = new Vector3(...spec.dimensions_m).multiplyScalar(scale);
  const thin = SPACECRAFT_LENGTH * 0.02;
  const panelThickness = PANEL_THICKNESS_M * scale;
  const group = new Group();

  const body = new Mesh(
    new BoxGeometry(size.x, size.y, size.z),
    new MeshStandardMaterial({ color: cssVar("--screen-los"), metalness: 0.35, roughness: 0.5, emissive: cssVar("--screen-los"), emissiveIntensity: 0.28 }),
  );
  // Comm patch face: gold plate with a raised patch antenna.
  const gold = new MeshStandardMaterial({ color: cssVar("--screen-accent"), metalness: 0.6, roughness: 0.35, emissive: cssVar("--screen-orbit"), emissiveIntensity: 0.25 });
  const commNormal = unit(spec.comm_patch_normal_body);
  const commFace = facePlate(commNormal, size, 0.94, thin, gold);
  const commPatch = facePlate(commNormal, size, 0.6, thin * 2.2, new MeshStandardMaterial({ color: cssVar("--screen-orbit"), metalness: 0.7, roughness: 0.3 }), true);
  // GPS patch: a small raised sky-blue square at the center of its face (between the panel hinges).
  const sky = cssVar("--beam-gps");
  const gpsPatch = facePlate(unit(spec.gps_patch_normal_body), size, 0.45, thin * 2.2, new MeshStandardMaterial({ color: sky, metalness: 0.3, roughness: 0.45, emissive: sky, emissiveIntensity: 0.45 }), true);

  const guides = buildGuides(size, (dir) => modelReach(spec, dir, size, panelThickness));
  group.add(body, buildPanels(spec, size, panelThickness), commFace, commPatch, gpsPatch, guides);
  group.userData.box = true; // lets the scene rebuild it when theme colors change
  return group;
}

/* ==========================================================================
   GLB SEAM
   Drop a model at web/public/models/spacecraft.glb and it replaces the box.
   Author it in meters, in body axes (+X, +Y, +Z as in the simulator; do not
   let the exporter convert to y-up, or rotate it back here). It is scaled by
   the same factor as the box, and keeps the body axes; the beams and cones
   are drawn around it by PointingOverlay.
   Returns null when the file is absent, so the caller keeps the box.
   ========================================================================== */
export async function loadGlbSpacecraft(spec: Spacecraft): Promise<Object3D | null> {
  const url = `${import.meta.env.BASE_URL}models/spacecraft.glb`;
  try {
    const probe = await fetch(url, { method: "HEAD" });
    const type = probe.headers.get("content-type") ?? "";
    // A dev server may answer unknown paths with index.html; that is not a model.
    if (!probe.ok || type.includes("text/html")) return null;
    const { GLTFLoader } = await import("three/examples/jsm/loaders/GLTFLoader.js");
    const gltf = await new GLTFLoader().loadAsync(url);
    const group = new Group();
    gltf.scene.scale.setScalar(spacecraftScale(spec));
    const size = new Vector3(...spec.dimensions_m).multiplyScalar(spacecraftScale(spec));
    group.add(gltf.scene, buildGuides(size));
    return group;
  } catch {
    return null;
  }
}

/** Free the GPU resources of an object tree. */
export function disposeTree(root: Object3D): void {
  root.traverse((node) => {
    const mesh = node as Partial<Mesh>;
    mesh.geometry?.dispose();
    const materials = Array.isArray(mesh.material) ? mesh.material : mesh.material ? [mesh.material] : [];
    for (const material of materials) {
      (material as MeshStandardMaterial).map?.dispose();
      material.dispose();
    }
  });
}
