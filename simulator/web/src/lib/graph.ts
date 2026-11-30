// Strip-chart plumbing shared by the instrument graphs: a canvas that redraws
// from the playback store (live or replay playhead), about 20 times a second,
// crisp on HiDPI, with theme colors read from the CSS tokens.
//
// Drawing is cheap: the buffer holds about a minute of frames (some 1,800);
// each trace is reduced to at most four points per device-pixel column
// (first, min, max, last) before it is stroked.

import { useEffect, useRef } from "react";
import type { SimFrame } from "./api";
import { playback } from "./playback";
import { cssVar, onThemeChange } from "./theme";

export interface GraphContext {
  ctx: CanvasRenderingContext2D;
  /** CSS pixels. */
  w: number;
  h: number;
  dpr: number;
  /** The displayed frame (live or replay playhead). */
  frame: SimFrame;
  color: (token: string) => string;
}

/**
 * Redraw at most this often [ms] while the frame changes (about 20 a second).
 * The traces move well under a pixel between redraws at any sim speed (the
 * window always spans about a minute of wall time), so a higher rate only
 * costs CPU. Size and theme changes redraw on the next animation frame.
 */
export const GRAPH_MIN_MS = 1000 / 20 - 2;
/** Graphs created so far; every other one is offset half a period so they do not all draw on the same frame. */
let graphCount = 0;

/**
 * Canvas that calls `render` when the displayed frame changes (at most every
 * GRAPH_MIN_MS), and at once when the size or the theme changes. With no
 * frame (offline, connecting) the canvas is cleared. Driven by the shared
 * playback loop, not its own requestAnimationFrame.
 */
export function useGraphCanvas(render: (g: GraphContext) => void) {
  const ref = useRef<HTMLCanvasElement>(null);
  const renderRef = useRef(render);
  renderRef.current = render;

  useEffect(() => {
    const canvas = ref.current;
    const ctx = canvas?.getContext("2d");
    if (!canvas || !ctx) return;
    let dirty = true;
    let last: SimFrame | null | undefined;
    let drawnAt = -Infinity;
    let offset = (graphCount++ % 2) * (GRAPH_MIN_MS / 2);
    // CSS size from the ResizeObserver, so drawing never forces a layout.
    let w = canvas.clientWidth;
    let h = canvas.clientHeight;
    let colors = new Map<string, string>();
    const color = (token: string) => {
      let value = colors.get(token);
      if (value === undefined) {
        value = cssVar(token) || "#888";
        colors.set(token, value);
      }
      return value;
    };
    const stopTheme = onThemeChange(() => {
      colors = new Map();
      dirty = true;
    });
    const resize = new ResizeObserver(([entry]) => {
      const box = entry.contentBoxSize?.[0];
      w = box ? box.inlineSize : entry.contentRect.width;
      h = box ? box.blockSize : entry.contentRect.height;
      dirty = true;
    });
    resize.observe(canvas);

    const tick = (now: number) => {
      if (!dirty && now - drawnAt < GRAPH_MIN_MS) return;
      const frame = playback.frameAt(now);
      if (frame === last && !dirty) return;
      last = frame;
      dirty = false;
      drawnAt = now + offset;
      offset = 0;
      const dpr = Math.max(1, window.devicePixelRatio || 1);
      const pw = Math.round(w * dpr);
      const ph = Math.round(h * dpr);
      if (canvas.width !== pw || canvas.height !== ph) {
        canvas.width = pw;
        canvas.height = ph;
      }
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, pw, ph);
      if (!frame || w === 0 || h === 0) return;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      renderRef.current({ ctx, w, h, dpr, frame, color });
    };
    const stopTick = playback.onTick(tick);
    return () => {
      stopTick();
      resize.disconnect();
      stopTheme();
    };
  }, []);

  return ref;
}

/** Growable (t, value) buffer; NaN values are gaps. Reused across redraws. */
export class Series {
  t = new Float64Array(2048);
  v = new Float64Array(2048);
  n = 0;

  reset(): void {
    this.n = 0;
  }

  push(t: number, v: number): void {
    if (this.n === this.t.length) {
      const t2 = new Float64Array(this.n * 2);
      const v2 = new Float64Array(this.n * 2);
      t2.set(this.t);
      v2.set(this.v);
      this.t = t2;
      this.v = v2;
    }
    this.t[this.n] = t;
    this.v[this.n] = v;
    this.n++;
  }
}

/** Visible window lengths, sim seconds (1 min to 6 h). */
const WINDOWS = [60, 120, 300, 600, 900, 1200, 1800, 2700, 3600, 5400, 7200, 10800, 14400, 21600];
/** Tick spacing candidates, sim seconds. */
const TICK_STEPS = [15, 30, 60, 120, 300, 600, 900, 1200, 1800, 3600, 7200];

/**
 * The x span of a graph: the shortest step from WINDOWS that holds the whole
 * buffer (oldest to newest buffered frame), so the minute of history fills
 * between about half and all of the width whatever the sim rate. In replay
 * the span stays put and the right edge follows the playhead, so scrubbing
 * back shows the history up to the playhead at the same scale. It grows at once and shrinks only once the buffer is well inside the
 * next smaller step, so it does not flicker. Reset per playback epoch.
 */
export class TimeWindow {
  private value = WINDOWS[0];
  private epoch = -1;

  update(span: number): number {
    if (playback.epoch !== this.epoch) {
      this.epoch = playback.epoch;
      this.value = WINDOWS[0];
    }
    const fit = WINDOWS.find((w) => w >= span) ?? WINDOWS[WINDOWS.length - 1];
    if (fit > this.value) this.value = fit;
    else if (fit < this.value) {
      const smaller = WINDOWS[WINDOWS.indexOf(this.value) - 1];
      if (smaller !== undefined && span < smaller * 0.85) this.value = fit;
    }
    return this.value;
  }
}

/** Minutes or hours, e.g. 2700 -> "45 min", 7200 -> "2 h". */
export function spanLabel(seconds: number): string {
  if (seconds >= 3600 && seconds % 3600 === 0) return `${seconds / 3600} h`;
  if (seconds >= 5400) return `${+(seconds / 3600).toFixed(1)} h`;
  return `${Math.round(seconds / 60)} min`;
}

function tickLabel(seconds: number): string {
  if (seconds >= 3600 && seconds % 3600 === 0) return `−${seconds / 3600}h`;
  if (seconds >= 60) return `−${Math.round(seconds / 60)}m`;
  return `−${seconds}s`;
}

export interface Plot {
  /** Plot area, CSS px. */
  x0: number;
  x1: number;
  /** Sim time at the right edge (displayed time) and the window length. */
  end: number;
  window: number;
}

export const xOf = (p: Plot, t: number) => p.x1 - ((p.end - t) / p.window) * (p.x1 - p.x0);

/** A 1-device-pixel line position, snapped so it renders crisp. */
export const snap = (v: number, dpr: number) => (Math.round(v * dpr) + 0.5) / dpr;

/**
 * Vertical time grid at fixed offsets back from the playhead (they do not
 * scroll; the data does), with labels along `labelY`. The right end reads
 * "now" live and "playhead" in replay.
 */
export function drawTimeGrid(g: GraphContext, p: Plot, top: number, bottom: number, labelY: number): void {
  const { ctx, dpr } = g;
  const step = TICK_STEPS.find((s) => p.window / s <= 5) ?? TICK_STEPS[TICK_STEPS.length - 1];
  ctx.strokeStyle = g.color("--graph-grid");
  ctx.lineWidth = 1 / dpr;
  ctx.fillStyle = g.color("--graph-text");
  ctx.font = `600 9.5px ${g.color("--font-mono-stack")}`;
  ctx.textBaseline = "alphabetic";
  ctx.beginPath();
  for (let back = step; back < p.window - 1e-6; back += step) {
    const x = snap(xOf(p, p.end - back), dpr);
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
  }
  ctx.stroke();
  ctx.textAlign = "center";
  for (let back = step; back < p.window - 1e-6; back += step) {
    const x = xOf(p, p.end - back);
    if (x - p.x0 < 16) continue;
    ctx.fillText(tickLabel(back), x, labelY);
  }
  ctx.textAlign = "right";
  ctx.fillText(playback.viewMode === "replay" ? "playhead" : "now", p.x1, labelY);
  // The left edge: the whole window back from the playhead, e.g. "−45m".
  ctx.textAlign = "left";
  ctx.fillText(tickLabel(p.window), 2, labelY);
}

/**
 * Stroke a series as one polyline, breaking at NaN values, reduced to the
 * first, lowest, highest, and last point in each device-pixel column.
 */
export function strokeSeries(g: GraphContext, p: Plot, s: Series, yOf: (v: number) => number, color: string, width = 1.5): void {
  const { ctx, dpr } = g;
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  ctx.beginPath();
  let col = NaN;
  let first = 0;
  let lo = 0;
  let hi = 0;
  let lastY = 0;
  let pen = false;
  let x = 0;
  const flush = () => {
    if (Number.isNaN(col)) return;
    const cx = col / dpr;
    if (!pen) {
      ctx.moveTo(cx, first);
      pen = true;
    } else ctx.lineTo(cx, first);
    if (lo !== first) ctx.lineTo(cx, lo);
    if (hi !== lo) ctx.lineTo(cx, hi);
    if (lastY !== hi) ctx.lineTo(cx, lastY);
    col = NaN;
  };
  for (let i = 0; i < s.n; i++) {
    const v = s.v[i];
    if (Number.isNaN(v)) {
      flush();
      pen = false;
      continue;
    }
    x = xOf(p, s.t[i]);
    if (x < p.x0 - 1) continue;
    const c = Math.round(x * dpr);
    const y = yOf(v);
    if (c !== col) {
      flush();
      col = c;
      first = lo = hi = lastY = y;
    } else {
      if (y < lo) lo = y;
      if (y > hi) hi = y;
      lastY = y;
    }
  }
  flush();
  ctx.stroke();
}

/**
 * A log axis in whole decades that fits the data, within bounds: `lo` from
 * loMin to loMax, `hi` from hiMin to hiMax (log10 units). It widens at once
 * and narrows only when the data has moved well inside the smaller range, so
 * it does not flicker at a decade boundary. Reset per playback epoch.
 */
export class DecadeRange {
  lo: number;
  hi: number;
  private epoch = -1;

  constructor(
    private readonly loMin: number,
    private readonly loMax: number,
    private readonly hiMin: number,
    private readonly hiMax: number,
  ) {
    this.lo = loMax;
    this.hi = hiMin;
  }

  update(min: number, max: number): void {
    if (playback.epoch !== this.epoch) {
      this.epoch = playback.epoch;
      this.lo = this.loMax;
      this.hi = this.hiMin;
    }
    if (!(min > 0) || !(max > 0)) return;
    const lo = Math.min(Math.max(Math.floor(Math.log10(min)), this.loMin), this.loMax);
    // Headroom: a peak just under a decade still gets the next one, so it does not ride the top edge.
    const hi = Math.min(Math.max(Math.ceil(Math.log10(max * 2)), this.hiMin), this.hiMax);
    if (lo < this.lo || Math.log10(min) > this.lo + 1.2) this.lo = lo;
    if (hi > this.hi || Math.log10(max * 2) < this.hi - 1.2) this.hi = hi;
  }

  /** y for value v in a strip from top to bottom (values clamp to the range). */
  y(v: number, top: number, bottom: number): number {
    const l = v > 0 ? Math.log10(v) : this.lo;
    const f = (Math.min(Math.max(l, this.lo), this.hi) - this.lo) / (this.hi - this.lo);
    return bottom - f * (bottom - top);
  }
}

/** Compact axis number: 0.01, 0.1, 1, 10, 100, 1k, 2.5k. */
export function axisNumber(v: number): string {
  const a = Math.abs(v);
  const sign = v < 0 ? "−" : "";
  if (a >= 1000) return `${sign}${+(a / 1000).toFixed(1)}k`;
  if (a >= 1 || a === 0) return `${sign}${+a.toFixed(0)}`;
  return `${sign}${+a.toPrecision(1)}`;
}
