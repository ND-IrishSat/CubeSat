// Number, unit, and clock formatting shared by the readouts.

const MINUS = "−";
export const DASH = "—";

/** Fixed decimals with a true minus sign; a dash for missing values. */
export function fmt(x: number | null | undefined, digits: number): string {
  if (x === null || x === undefined || !Number.isFinite(x)) return DASH;
  const text = Math.abs(x).toFixed(digits);
  return x < 0 && Number(text) !== 0 ? MINUS + text : text;
}

export function withUnit(x: number | null | undefined, digits: number, unit: string): string {
  if (x === null || x === undefined || !Number.isFinite(x)) return DASH;
  return fmt(x, digits) + unit;
}

const pad = (n: number) => String(n).padStart(2, "0");

/** Mission elapsed time as HH:MM:SS (hours keep counting past 99). */
export function clock(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return "--:--:--";
  const s = Math.max(0, Math.floor(seconds));
  return `${pad(Math.floor(s / 3600))}:${pad(Math.floor((s % 3600) / 60))}:${pad(s % 60)}`;
}

/** Mission clock from seconds since the scenario started, e.g. "T+00:12:05". */
export function missionClock(seconds: number | null | undefined): string {
  return `T+${clock(seconds)}`;
}

/** 10 -> "10×". */
export function speedLabel(speed: number): string {
  return `${+speed.toFixed(2)}×`;
}

/** Seconds since the Unix epoch as UTC, e.g. "2026-11-30 16:12:05Z". */
export function utcClock(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return DASH;
  const d = new Date(Math.floor(seconds) * 1000);
  const date = `${d.getUTCFullYear()}-${pad(d.getUTCMonth() + 1)}-${pad(d.getUTCDate())}`;
  return `${date} ${pad(d.getUTCHours())}:${pad(d.getUTCMinutes())}:${pad(d.getUTCSeconds())}Z`;
}
