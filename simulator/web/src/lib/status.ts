// Status pills derived from the current frame. Each slot is always present
// and always carries a word, so the row never reflows.

import type { SimFrame } from "./api";

export type Tone = "ok" | "info" | "warn" | "danger" | "idle" | "gold";

export interface Status {
  key: string;
  tone: Tone;
  label: string;
}

export const ON_TARGET_DEG = 1;
export const SETTLING_DEG = 5;

/** Indexes of the wheels the simulator reports as saturated. */
export function saturatedWheels(frame: SimFrame): number[] {
  return (frame.wheel_saturated ?? []).flatMap((saturated, i) => (saturated ? [i] : []));
}

export function pointingStatus(err: number | null): Status {
  if (err === null) return { key: "pointing", tone: "info", label: "Detumbling" };
  if (err < ON_TARGET_DEG) return { key: "pointing", tone: "ok", label: "On target" };
  if (err < SETTLING_DEG) return { key: "pointing", tone: "info", label: "Settling" };
  return { key: "pointing", tone: "warn", label: "Slewing" };
}

export function deriveStatus(frame: SimFrame | null): Status[] {
  if (!frame) {
    return [
      { key: "station", tone: "idle", label: "Station: no data" },
      { key: "downlink", tone: "idle", label: "Downlink: no data" },
      { key: "pointing", tone: "idle", label: "Pointing: no data" },
      { key: "gps", tone: "idle", label: "GPS: no data" },
      { key: "sun", tone: "idle", label: "Sun: no data" },
      { key: "torquers", tone: "idle", label: "Torquers: no data" },
    ];
  }
  return [
    frame.station_visible
      ? { key: "station", tone: "ok", label: "Station in view" }
      : { key: "station", tone: "idle", label: "Station below horizon" },
    // Downlink only: the station hears the spacecraft. There is no uplink.
    frame.downlink === undefined
      ? { key: "downlink", tone: "idle", label: "Downlink: no data" }
      : frame.downlink
        ? { key: "downlink", tone: "ok", label: "Downlink" }
        : { key: "downlink", tone: "idle", label: "No downlink" },
    pointingStatus(frame.err_deg),
    frame.gps_locked === undefined
      ? { key: "gps", tone: "idle", label: "GPS: no data" }
      : frame.gps_locked
        ? { key: "gps", tone: "info", label: "GPS lock" }
        : { key: "gps", tone: "idle", label: "GPS searching" },
    frame.eclipse === undefined
      ? { key: "sun", tone: "idle", label: "Sun: no data" }
      : frame.eclipse
        ? { key: "sun", tone: "idle", label: "Eclipse" }
        : { key: "sun", tone: "gold", label: "Sunlit" },
    frame.torquers_on
      ? { key: "torquers", tone: "info", label: "Torquers on" }
      : { key: "torquers", tone: "idle", label: "Torquers off" },
  ];
}
