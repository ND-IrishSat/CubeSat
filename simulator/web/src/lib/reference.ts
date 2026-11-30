// What the active mode is pointing at, as an inertial direction: the sun for
// sun point, momentum dump, and orient; the station for ground point; zenith
// for GPS point. Null when there is no target (boot, detumble, safe).

import type { SimFrame, Vec3 } from "./api";

export type ReferenceKind = "sun" | "station" | "zenith";

export interface Reference {
  kind: ReferenceKind;
  /** Unit vector, ECI. */
  dir: Vec3;
}

export const REFERENCE_LABEL: Record<ReferenceKind, string> = {
  sun: "the sun",
  station: "the station",
  zenith: "zenith",
};

function normalized(v: Vec3): Vec3 | null {
  const n = Math.hypot(v[0], v[1], v[2]);
  return n > 0 ? [v[0] / n, v[1] / n, v[2] / n] : null;
}

/** True when the active mode aims at the sun: orient, or sun point and momentum dump under OPERATIONAL. */
export function aimsAtSun(frame: Pick<SimFrame, "mode" | "submode"> | null): boolean {
  if (!frame) return false;
  const sub = frame.mode === "OPERATIONAL" ? frame.submode : null;
  return frame.mode === "ORIENT_TRANSITION" || sub === "SUN_POINT" || sub === "MOMENTUM_DUMP";
}

export function pointingReference(frame: SimFrame | null): Reference | null {
  if (!frame || !frame.q_target) return null;
  const sub = frame.mode === "OPERATIONAL" ? frame.submode : null;
  let kind: ReferenceKind | null = null;
  if (aimsAtSun(frame)) kind = "sun";
  else if (sub === "GROUND_POINT") kind = "station";
  else if (sub === "GPS_POINT") kind = "zenith";
  if (!kind) return null;
  const raw: Vec3 =
    kind === "sun"
      ? frame.sun_eci
      : kind === "station"
        ? [frame.station_eci[0] - frame.r_eci[0], frame.station_eci[1] - frame.r_eci[1], frame.station_eci[2] - frame.r_eci[2]]
        : frame.r_eci;
  const dir = normalized(raw);
  return dir ? { kind, dir } : null;
}
