// Blend two stream frames for a sim time between them, so the console moves
// smoothly although frames arrive irregularly and, at high speeds, many sim
// seconds apart.
//
//   - position: cubic Hermite through both states (r and v), velocity its derivative;
//   - attitude and desired attitude: slerp along the shorter path;
//   - Earth angle, longitude, heading, and LVLH roll and yaw: along the shorter way around;
//   - sun and station directions: normalized lerp;
//   - readouts (wheel rpm, errors, rates, angles, share of the last orbit in
//     each mode): linear (a mode missing from a share counts as 0).
//
// Discrete values (mode, submode, reason, flags, labels) come from the earlier
// frame, so they switch when the playhead reaches the later one.

import type { OrbitSharePct, Quat, SimFrame, Vec3 } from "./api";

const lerp = (a: number, b: number, u: number) => a + (b - a) * u;

/** Linear blend when both are numbers; otherwise the earlier value. */
function lerpMaybe<T extends number | null | undefined>(a: T, b: T, u: number): T {
  return typeof a === "number" && typeof b === "number" ? (lerp(a, b, u) as T) : a;
}

/** An angle in degrees brought into [-180, 180). */
const wrap180 = (deg: number) => ((((deg + 180) % 360) + 360) % 360) - 180;
/** An angle in degrees brought into [0, 360). */
const wrap360 = (deg: number) => ((deg % 360) + 360) % 360;

/** Share of the last orbit per mode: linear, a mode missing on one side counting as 0. */
function lerpShare(a: OrbitSharePct | undefined, b: OrbitSharePct | undefined, u: number): OrbitSharePct | undefined {
  if (!a || !b) return a;
  const out: OrbitSharePct = {};
  for (const key of new Set([...Object.keys(a), ...Object.keys(b)])) out[key] = lerp(a[key] ?? 0, b[key] ?? 0, u);
  return out;
}

/** Shorter-way blend of two angles (any period). */
function lerpAngle(a: number, b: number, u: number, period: number): number {
  let d = (b - a) % period;
  if (d > period / 2) d -= period;
  if (d < -period / 2) d += period;
  return a + d * u;
}

function nlerp(a: Vec3, b: Vec3, u: number): Vec3 {
  const x = lerp(a[0], b[0], u);
  const y = lerp(a[1], b[1], u);
  const z = lerp(a[2], b[2], u);
  const n = Math.hypot(x, y, z);
  return n > 0 ? [x / n, y / n, z / n] : a;
}

/** Lerp, then rescale to the interpolated length (for points that turn about the Earth's center). */
function lerpOnSphere(a: Vec3, b: Vec3, u: number): Vec3 {
  const dir = nlerp(a, b, u);
  const r = lerp(Math.hypot(...a), Math.hypot(...b), u);
  return [dir[0] * r, dir[1] * r, dir[2] * r];
}

/** Spherical blend of unit quaternions (scalar first), along the shorter path. */
export function slerp(a: Readonly<Quat>, b: Readonly<Quat>, u: number): Quat {
  let [bw, bx, by, bz] = b;
  let dot = a[0] * bw + a[1] * bx + a[2] * by + a[3] * bz;
  if (dot < 0) {
    dot = -dot;
    bw = -bw;
    bx = -bx;
    by = -by;
    bz = -bz;
  }
  let ka: number;
  let kb: number;
  if (dot > 0.9995) {
    ka = 1 - u;
    kb = u;
  } else {
    const theta = Math.acos(Math.min(dot, 1));
    const s = Math.sin(theta);
    ka = Math.sin((1 - u) * theta) / s;
    kb = Math.sin(u * theta) / s;
  }
  const q: Quat = [ka * a[0] + kb * bw, ka * a[1] + kb * bx, ka * a[2] + kb * by, ka * a[3] + kb * bz];
  const n = Math.hypot(...q);
  return n > 0 ? [q[0] / n, q[1] / n, q[2] / n, q[3] / n] : [...a];
}

/**
 * Cubic Hermite position and velocity at fraction u of a step of h sim
 * seconds, from the positions and velocities at both ends.
 */
function hermite(r0: Vec3, v0: Vec3, r1: Vec3, v1: Vec3, u: number, h: number): { r: Vec3; v: Vec3 } {
  const u2 = u * u;
  const u3 = u2 * u;
  const h00 = 2 * u3 - 3 * u2 + 1;
  const h10 = u3 - 2 * u2 + u;
  const h01 = -2 * u3 + 3 * u2;
  const h11 = u3 - u2;
  // derivatives with respect to u
  const d00 = 6 * u2 - 6 * u;
  const d10 = 3 * u2 - 4 * u + 1;
  const d01 = -6 * u2 + 6 * u;
  const d11 = 3 * u2 - 2 * u;
  const r: Vec3 = [0, 0, 0];
  const v: Vec3 = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    r[i] = h00 * r0[i] + h10 * h * v0[i] + h01 * r1[i] + h11 * h * v1[i];
    v[i] = (d00 * r0[i] + d10 * h * v0[i] + d01 * r1[i] + d11 * h * v1[i]) / h;
  }
  return { r, v };
}

/**
 * The frame at sim time `t`, with a.t <= t <= b.t. Returns `a` or `b` itself
 * at the ends, so a still playhead keeps the same object.
 */
export function interpolateFrame(a: SimFrame, b: SimFrame, t: number): SimFrame {
  const h = b.t - a.t;
  if (!(h > 0) || t <= a.t) return a;
  if (t >= b.t) return b;
  const u = (t - a.t) / h;
  const { r, v } = hermite(a.r_eci, a.v_eci, b.r_eci, b.v_eci, u, h);
  // A readout whose meaning changes between the frames (new aim) is not blended.
  const sameAim = a.aim_label === b.aim_label && a.mode === b.mode && a.submode === b.submode;
  return {
    ...a,
    t,
    t_rel: lerp(a.t_rel, b.t_rel, u),
    utc: lerpMaybe(a.utc, b.utc, u),
    earth_angle: lerpAngle(a.earth_angle, b.earth_angle, u, 2 * Math.PI),
    r_eci: r,
    v_eci: v,
    lat_deg: lerp(a.lat_deg, b.lat_deg, u),
    lon_deg: lerpAngle(a.lon_deg, b.lon_deg, u, 360),
    alt_km: lerp(a.alt_km, b.alt_km, u),
    q: slerp(a.q, b.q, u),
    q_target: a.q_target && b.q_target ? slerp(a.q_target, b.q_target, u) : a.q_target,
    err_deg: sameAim ? lerpMaybe(a.err_deg, b.err_deg, u) : a.err_deg,
    aim_deg: sameAim ? lerpMaybe(a.aim_deg, b.aim_deg, u) : a.aim_deg,
    rate_dps: lerp(a.rate_dps, b.rate_dps, u),
    wheel_rpm: a.wheel_rpm.map((w, i) => lerp(w, b.wheel_rpm[i] ?? w, u)),
    h_wheels_mNms: lerp(a.h_wheels_mNms, b.h_wheels_mNms, u),
    sun_eci: nlerp(a.sun_eci, b.sun_eci, u),
    station_eci: lerpOnSphere(a.station_eci, b.station_eci, u),
    station_elevation_deg: lerp(a.station_elevation_deg, b.station_elevation_deg, u),
    comm_off_boresight_deg: lerpMaybe(a.comm_off_boresight_deg, b.comm_off_boresight_deg, u),
    gps_off_zenith_deg: lerpMaybe(a.gps_off_zenith_deg, b.gps_off_zenith_deg, u),
    // The fix age drops to zero on a new fix; do not blend across that.
    gps_fix_age_s:
      typeof a.gps_fix_age_s === "number" && typeof b.gps_fix_age_s === "number" && b.gps_fix_age_s >= a.gps_fix_age_s
        ? lerp(a.gps_fix_age_s, b.gps_fix_age_s, u)
        : a.gps_fix_age_s,
    orbit_share_pct: lerpShare(a.orbit_share_pct, b.orbit_share_pct, u),
    attitude_lvlh_deg:
      a.attitude_lvlh_deg && b.attitude_lvlh_deg
        ? {
            roll: wrap180(lerpAngle(a.attitude_lvlh_deg.roll, b.attitude_lvlh_deg.roll, u, 360)),
            pitch: lerp(a.attitude_lvlh_deg.pitch, b.attitude_lvlh_deg.pitch, u),
            yaw: wrap180(lerpAngle(a.attitude_lvlh_deg.yaw, b.attitude_lvlh_deg.yaw, u, 360)),
          }
        : a.attitude_lvlh_deg,
    heading_deg:
      typeof a.heading_deg === "number" && typeof b.heading_deg === "number" ? wrap360(lerpAngle(a.heading_deg, b.heading_deg, u, 360)) : a.heading_deg,
    speed_km_s: lerpMaybe(a.speed_km_s, b.speed_km_s, u),
    ground_speed_km_s: lerpMaybe(a.ground_speed_km_s, b.ground_speed_km_s, u),
  };
}
