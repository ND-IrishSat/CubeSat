// Frame math between the simulator (ECI, z up) and three.js (y up).
//
//   (x, y, z)_eci  ->  (x, z, -y)_three
//
// which is the rotation Q_M: -90 degrees about +X. One scene unit is one Earth
// radius. Body axes map straight onto the spacecraft object's local axes.

import { Quaternion, Vector3 } from "three";
import type { Quat, Vec3 } from "./api";

export const EARTH_RADIUS_M = 6378137;

/** Rotation that takes ECI axes to three.js world axes. */
export const Q_M = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), -Math.PI / 2);

/** Map an ECI vector to three.js world axes, with an optional scale. */
export function eciToThree(v: Readonly<Vec3>, out: Vector3, scale = 1): Vector3 {
  return out.set(v[0] * scale, v[2] * scale, -v[1] * scale);
}

/** ECI position in meters to scene units. */
export function eciMetersToScene(v: Readonly<Vec3>, out: Vector3): Vector3 {
  return eciToThree(v, out, 1 / EARTH_RADIUS_M);
}

const conjugate = new Quaternion();

/**
 * World orientation of the spacecraft object from the simulator attitude.
 * q is body <- inertial, so the object (body -> world) takes its conjugate,
 * then Q_M carries inertial axes into three.js axes.
 */
export function attitudeToThree(q: Readonly<Quat>, out: Quaternion): Quaternion {
  conjugate.set(-q[1], -q[2], -q[3], q[0]);
  return out.copy(Q_M).multiply(conjugate);
}

const r = new Vector3();
const v = new Vector3();
const n = new Vector3();
const e2 = new Vector3();

/**
 * Predicted orbit from one state vector: the circle of radius |r| in the
 * plane of r and v, written into `out` as xyz triples in scene units.
 */
export function orbitRing(rEci: Readonly<Vec3>, vEci: Readonly<Vec3>, out: Float32Array): void {
  eciMetersToScene(rEci, r);
  eciToThree(vEci, v);
  const radius = r.length();
  n.crossVectors(r, v);
  if (radius === 0 || n.lengthSq() === 0) return;
  n.normalize();
  r.divideScalar(radius);
  e2.crossVectors(n, r);
  const count = out.length / 3;
  for (let i = 0; i < count; i++) {
    const a = (i / (count - 1)) * 2 * Math.PI;
    const c = Math.cos(a) * radius;
    const s = Math.sin(a) * radius;
    out[i * 3] = r.x * c + e2.x * s;
    out[i * 3 + 1] = r.y * c + e2.y * s;
    out[i * 3 + 2] = r.z * c + e2.z * s;
  }
}
