// Types and client for the simulator API. Every URL is relative (/api/...):
// the Python server serves this UI and the API from one port, and the Vite
// dev server proxies /api to it.

export type Vec3 = [number, number, number];
/** Scalar first, [w, x, y, z]. Rotates inertial into body (body <- inertial). */
export type Quat = [number, number, number, number];

/** A run the console can restart into. */
export interface ScenarioInfo {
  /** Command value, e.g. "normal". */
  name: string;
  /** Key caption, e.g. "Normal". */
  label: string;
  /** Mode key the run starts in, e.g. "BOOT". */
  start: string;
  /** One-line description, e.g. "Boot → detumble → orient → operational". */
  detail: string;
}

export interface ModeInfo {
  /** The key frames carry in `mode`, e.g. "ORIENT_TRANSITION". */
  key: string;
  /** Display name, e.g. "Orient". */
  label: string;
}

export interface SubmodeInfo {
  /** The key frames carry in `submode`, e.g. "SUN_POINT". */
  key: string;
  label: string;
  detail: string;
}

export interface SimConfig {
  name: string;
  orbit: { altitude_km: number; inclination_deg: number; period_s: number };
  station: { name: string; lat_deg: number; lon_deg: number; min_elevation_deg: number };
  spacecraft: {
    dimensions_m: Vec3;
    comm_patch_normal_body: Vec3;
    gps_patch_normal_body: Vec3;
    panel_normal_body: Vec3;
    wheel_max_rpm: number;
    /** Comm patch beam half-angle, deg (narrow). */
    comm_half_beamwidth_deg?: number;
    /** GPS patch half field of view, deg (wide). */
    gps_half_fov_deg?: number;
  };
  scenarios: ScenarioInfo[];
  speeds: number[];
  /** Main flight modes. The flight software switches them; the UI only shows them. */
  modes: ModeInfo[];
  /** Pointing sub-modes inside OPERATIONAL. */
  submodes: SubmodeInfo[];
}

export interface SimFrame {
  /** Sim seconds. Jumps backward when a scenario restarts. */
  t: number;
  /** Seconds since the scenario started. */
  t_rel: number;
  running: boolean;
  /** Scenario name, e.g. "normal". */
  scenario: string;
  speed: number;
  /** Measured sim time over wall time. */
  rate_actual?: number;
  /** One of the config mode keys. */
  mode: string;
  /** One of the config sub-mode keys, or null outside OPERATIONAL. */
  submode: string | null;
  /** Why the last change happened. */
  reason: string;
  /** The detumble scenario finished and is about to loop. */
  stable: boolean;
  /** Earth rotation angle, rad. ECEF and ECI coincide at t = 0. */
  earth_angle: number;
  r_eci: Vec3;
  v_eci: Vec3;
  lat_deg: number;
  lon_deg: number;
  alt_km: number;
  q: Quat;
  /** Desired attitude; null when there is no target (detumble). */
  q_target: Quat | null;
  /** Pointing error, deg; null when there is no target. */
  err_deg: number | null;
  /** What is being aimed, e.g. "Comm patch to station". */
  aim_label: string;
  aim_deg: number | null;
  rate_dps: number;
  wheel_rpm: number[];
  /** One flag per wheel: at its speed limit. */
  wheel_saturated: boolean[];
  h_wheels_mNms: number;
  torquers_on: boolean;
  /** Unit vector to the sun, ECI. */
  sun_eci: Vec3;
  station_eci: Vec3;
  station_visible: boolean;
  station_elevation_deg: number;
  /** Sim time as seconds since the Unix epoch; null when the run has no calendar date. */
  utc?: number | null;
  /** The spacecraft is in Earth's shadow. */
  eclipse?: boolean;
  /**
   * The station can hear the spacecraft: station above its elevation mask and
   * inside the comm patch beam. There is no uplink.
   */
  downlink?: boolean;
  /** Angle from the comm patch boresight to the station, deg. */
  comm_off_boresight_deg?: number | null;
  /** The GPS receiver is tracking (zenith inside the GPS cone long enough). */
  gps_locked?: boolean;
  /** Angle from the GPS patch boresight to zenith, deg. */
  gps_off_zenith_deg?: number | null;
  /** Seconds since the last GPS fix. */
  gps_fix_age_s?: number | null;
  /**
   * Percent of the last orbit (rolling, one orbit period of sim time) spent
   * in each mode: keyed by sub-mode while OPERATIONAL (e.g. "GPS_POINT"),
   * else by mode (e.g. "DETUMBLE"). Missing keys are 0. Before a full orbit
   * has run, the percents are of the time run so far.
   */
  orbit_share_pct?: OrbitSharePct;
  /**
   * Body attitude relative to the local orbit frame (LVLH: x along travel in
   * the orbit plane, z to nadir, y opposite the orbit normal), as 3-2-1 Euler
   * angles, deg. Roll and yaw are in ±180, pitch in ±90; all 0 is aligned with LVLH.
   */
  attitude_lvlh_deg?: { roll: number; pitch: number; yaw: number };
  /** Ground-track heading, deg clockwise from north, 0 to 360. */
  heading_deg?: number;
  /** Inertial orbital speed, km/s. */
  speed_km_s?: number;
  /** Speed of the sub-satellite point over the ground, km/s. */
  ground_speed_km_s?: number;
}

/** Mode key (e.g. "GPS_POINT") to percent of the last orbit spent in it; see SimFrame.orbit_share_pct. */
export type OrbitSharePct = Partial<Record<string, number>>;

export type Command =
  | { cmd: "play" }
  | { cmd: "pause" }
  | { cmd: "scenario"; value: string }
  | { cmd: "reset" }
  | { cmd: "speed"; value: number };

export type CommandResult = { ok: true } | { ok: false; error: string };

export const API = {
  config: "/api/config",
  stream: "/api/stream",
  command: "/api/command",
  exportCsv: "/api/export.csv",
} as const;

export async function fetchConfig(signal?: AbortSignal): Promise<SimConfig> {
  const res = await fetch(API.config, { signal, headers: { Accept: "application/json" } });
  if (!res.ok) throw new Error(`config: HTTP ${res.status}`);
  return (await res.json()) as SimConfig;
}

export async function postCommand(command: Command): Promise<CommandResult> {
  try {
    const res = await fetch(API.command, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(command),
    });
    const body: unknown = await res.json().catch(() => null);
    if (isCommandResult(body)) return body;
    return res.ok ? { ok: true } : { ok: false, error: `HTTP ${res.status}` };
  } catch {
    return { ok: false, error: "Simulator unreachable" };
  }
}

function isCommandResult(x: unknown): x is CommandResult {
  return typeof x === "object" && x !== null && typeof (x as { ok?: unknown }).ok === "boolean";
}

export function isFrame(x: unknown): x is SimFrame {
  if (typeof x !== "object" || x === null) return false;
  const f = x as Partial<SimFrame>;
  return typeof f.t === "number" && Array.isArray(f.q) && Array.isArray(f.r_eci);
}
