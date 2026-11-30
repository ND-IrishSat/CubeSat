// What the console shows, and when. Every component and both 3D loops read
// the displayed frame from here, never the raw stream.
//
// Live: the view runs a little behind the newest frame (an adaptive delay of
// about 1.75 frame intervals plus room for jitter, 0.07 to 0.6 s) and blends the
// two buffered frames on either side of its playhead (interpolate.ts). The
// playhead is a sim clock that advances at the measured sim rate and is eased
// toward "newest minus the delay", so uneven arrivals do not show as uneven
// motion.
//
// Replay: the last minute of frames (wall time while running) stays in a ring
// buffer. Scrubbing moves a playhead through it; the whole console shows the
// blended frame there. Replay can play forward at the pace it was first shown;
// when it catches up with the newest frame it goes live and the simulator
// resumes. Replay is view only: the simulator stays paused, and going back to
// live resumes it from where it stopped, not from the replayed moment.
//
// The buffer is cleared when the scenario changes or the run restarts (sim
// time jumps back) and when the simulator goes offline.

import { useRef, useSyncExternalStore } from "react";
import type { SimConfig, SimFrame } from "./api";
import { send } from "./commands";
import { interpolateFrame } from "./interpolate";
import { simStore, type Connection } from "./sim-store";
import { prefersReducedMotion } from "./theme";
import { clamp } from "./utils";

export type ViewMode = "live" | "replay";

export interface ConsoleSnapshot {
  connection: Connection;
  config: SimConfig | null;
  /** The newest frame as received: server state (running, scenario, speed). */
  live: SimFrame | null;
  /** The frame to show: blended at the live or replay playhead. */
  frame: SimFrame | null;
  mode: ViewMode;
  /** Replay is playing forward (only in replay). */
  replayPlaying: boolean;
  /** Wall seconds of history in the buffer (0 to REPLAY_WINDOW_S). */
  history: number;
  /** Wall seconds the replay playhead is behind the newest frame; 0 while live. */
  behind: number;
}

/** Wall seconds of running time the replay buffer keeps. */
export const REPLAY_WINDOW_S = 60;

/** One key per mode for coloring: the sub-mode while OPERATIONAL (e.g. "GPS_POINT"), else the mode. */
export function modeKey(frame: Pick<SimFrame, "mode" | "submode">): string {
  return frame.mode === "OPERATIONAL" && frame.submode ? frame.submode : frame.mode;
}
/** A pause longer than this between frames counts as this much buffer time. */
const MAX_GAP_S = 1;
/** Live delay bounds, wall seconds. */
const MIN_DELAY_S = 0.07;
const MAX_DELAY_S = 0.6;
const DELAY_INTERVALS = 1.75;
/** How fast the live playhead is pulled onto its target, and how fast replay glides to a new playhead [s]. */
const LIVE_EASE_S = 0.8;
const REPLAY_EASE_S = 0.07;
/** Weight of each new frame in the measured sim rate (about a 0.7 s average at 30 frames a second). */
const RATE_SMOOTHING = 0.05;
/** The live clock is not corrected while within this fraction of the delay of its target. */
const DEAD_BAND = 0.5;
/** React readouts update at most this often [ms] (the 3D loops read every frame). */
const PUBLISH_MS = 1000 / 30 - 1;

interface Entry {
  frame: SimFrame;
  /** Buffer clock: wall seconds while frames were advancing. */
  w: number;
}

class Playback {
  private entries: Entry[] = [];
  private latest: SimFrame | null = null;
  private lastAdvanceAt = 0;
  /** Mean wall seconds between advancing frames, and the mean deviation from it. */
  private interval = 1 / 30;
  private jitter = 0;
  /** Mean deviation of each frame's sim-time step from rate x gap, sim seconds (the sim runs in bursts on a busy machine). */
  private simJitter = 0;
  /** Sim seconds per wall second, measured from the buffer. */
  private rate = 0;

  private mode: ViewMode = "live";
  private liveT = NaN;
  private replayW = 0;
  private replayT = NaN;
  private wasRunning = false;
  private replayPlaying = false;

  private clockAt = 0;
  private display: SimFrame | null = null;
  private key: { a: SimFrame | null; b: SimFrame | null; t: number } = { a: null, b: null, t: NaN };

  private snapshot: ConsoleSnapshot = { connection: "connecting", config: null, live: null, frame: null, mode: "live", replayPlaying: false, history: 0, behind: 0 };
  private listeners = new Set<() => void>();
  private publishedAt = 0;
  private urgent = true;
  private raf = 0;
  private tickers = new Set<(now: number) => void>();
  /** Bumped whenever the buffer is cleared (new scenario, restart, offline). */
  epoch = 0;

  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  getSnapshot = (): ConsoleSnapshot => this.snapshot;

  /**
   * Run `tick` on every animation frame, after the playhead has advanced (one
   * shared requestAnimationFrame loop drives the 3D views and the graphs).
   * Returns a function that stops the calls.
   */
  onTick(tick: (now: number) => void): () => void {
    this.tickers.add(tick);
    return () => this.tickers.delete(tick);
  }

  /** Follow the stream and publish to React. Returns a function that stops it. */
  start(): () => void {
    const stopFrames = simStore.onFrame((frame, at) => this.ingest(frame, at));
    // Connection and config changes show at once; frames go through the throttle.
    const stopStore = simStore.subscribe(() => {
      const { connection, config } = simStore.getSnapshot();
      if (connection !== this.snapshot.connection || config !== this.snapshot.config) this.urgent = true;
    });
    const loop = (now: number) => {
      this.raf = requestAnimationFrame(loop);
      this.advance(now);
      this.tickers.forEach((tick) => tick(now));
      this.publish(now);
    };
    this.raf = requestAnimationFrame(loop);
    return () => {
      stopFrames();
      stopStore();
      cancelAnimationFrame(this.raf);
    };
  }

  /** The frame to draw at animation time `now` (a requestAnimationFrame timestamp). */
  frameAt(now: number): SimFrame | null {
    this.advance(now);
    return this.display;
  }

  /**
   * Read-only history for the graphs: calls `visit` for each buffered frame
   * with sim time from `from` up to the displayed time (live or replay
   * playhead), oldest first, then once for the displayed (blended) frame.
   * Call after frameAt(now). Returns the sim times of the oldest and newest
   * buffered frames and the displayed time, or null with nothing to show.
   * Frames must not be mutated.
   */
  visitHistory(from: number, visit: (frame: SimFrame) => void): { first: number; newest: number; shown: number } | null {
    const shown = this.display;
    if (this.entries.length === 0 || !shown) return null;
    const end = shown.t;
    let i = this.floorIndex(from, (e) => e.frame.t);
    for (; i < this.entries.length; i++) {
      const frame = this.entries[i].frame;
      if (frame.t >= end) break;
      if (frame.t >= from) visit(frame);
    }
    visit(shown);
    return { first: this.entries[0].frame.t, newest: this.newest().frame.t, shown: end };
  }

  /**
   * The buffer as runs of one mode (the sub-mode while OPERATIONAL), oldest
   * first, on the buffer clock (wall seconds), for the replay bar's mode
   * timeline. `first` and `newest` are the clock at the ends of the buffer.
   */
  modeRuns(): { first: number; newest: number; runs: { key: string; from: number; to: number }[] } | null {
    if (this.entries.length < 2) return null;
    const runs: { key: string; from: number; to: number }[] = [];
    for (const { frame, w } of this.entries) {
      const key = modeKey(frame);
      const last = runs[runs.length - 1];
      if (last && last.key === key) last.to = w;
      else {
        if (last) last.to = w; // a run lasts until the next one starts
        runs.push({ key, from: w, to: w });
      }
    }
    return { first: this.entries[0].w, newest: this.newest().w, runs };
  }

  get viewMode(): ViewMode {
    return this.mode;
  }

  /** Start replay at the frame on screen. False when there is nothing to replay. */
  enterReplay(): boolean {
    if (this.mode === "replay") return true;
    if (this.entries.length < 2) return false;
    this.wasRunning = this.latest?.running ?? false;
    const t = this.display?.t ?? this.newest().frame.t;
    this.mode = "replay";
    this.replayT = t;
    this.replayW = this.wAtT(t);
    this.urgent = true;
    return true;
  }

  /** Move the replay playhead to `behind` wall seconds before the newest frame. */
  scrubTo(behind: number): void {
    if (this.mode !== "replay" || this.entries.length === 0) return;
    const end = this.newest().w;
    this.replayW = clamp(end - behind, this.entries[0].w, end);
    this.urgent = true;
  }

  /** Play the replay forward from the playhead, at the pace it was first shown. */
  playReplay(): void {
    if (this.mode !== "replay") return;
    // At the end already: nothing left to replay, so go live.
    if (this.entries.length === 0 || this.replayW >= this.newest().w - 1e-3) {
      this.goLive();
      return;
    }
    this.replayPlaying = true;
    this.urgent = true;
  }

  pauseReplay(): void {
    if (!this.replayPlaying) return;
    this.replayPlaying = false;
    this.urgent = true;
  }

  /** Leave replay and run the simulator (the Live key, or replay reaching the newest frame). */
  goLive(): void {
    this.exitReplay();
    void send({ cmd: "play" });
  }

  /** Back to live. Returns whether the simulator was running when replay began. */
  exitReplay(): boolean {
    const was = this.wasRunning;
    this.replayPlaying = false;
    if (this.mode === "replay") {
      this.mode = "live";
      this.liveT = NaN; // snap to live
      this.urgent = true;
    }
    this.wasRunning = false;
    return was;
  }

  // ---- internals ----

  private newest(): Entry {
    return this.entries[this.entries.length - 1];
  }

  private clear(): void {
    this.entries = [];
    this.liveT = NaN;
    this.replayT = NaN;
    this.rate = 0;
    this.epoch++;
    if (this.mode === "replay") this.mode = "live";
    this.wasRunning = false;
    this.replayPlaying = false;
    this.urgent = true;
  }

  private ingest(frame: SimFrame | null, at: number): void {
    if (!frame) {
      this.latest = null;
      this.display = null;
      this.clear();
      return;
    }
    let last: Entry | undefined = this.entries[this.entries.length - 1];
    if (last && (frame.scenario !== last.frame.scenario || frame.t < last.frame.t - 1e-6)) {
      this.clear();
      last = undefined;
    }
    this.latest = frame;
    if (!last) {
      this.entries.push({ frame, w: 0 });
      this.lastAdvanceAt = at;
      return;
    }
    if (frame.t <= last.frame.t + 1e-9) {
      // Same sim time (paused): keep the newer copy for its flags; buffer time does not advance.
      this.entries[this.entries.length - 1] = { frame, w: last.w };
      return;
    }
    const gap = Math.max(0, (at - this.lastAdvanceAt) / 1000);
    this.lastAdvanceAt = at;
    const w = last.w + Math.min(gap, MAX_GAP_S);
    if (gap <= MAX_GAP_S) {
      this.interval += (clamp(gap, 0.005, MAX_GAP_S) - this.interval) * 0.1;
      this.jitter += (Math.abs(gap - this.interval) - this.jitter) * 0.1;
      if (this.rate > 0) this.simJitter += (Math.abs(frame.t - last.frame.t - this.rate * gap) - this.simJitter) * 0.1;
    }
    this.entries.push({ frame, w });
    let drop = 0;
    while (drop < this.entries.length - 2 && this.entries[drop].w < w - REPLAY_WINDOW_S) drop++;
    if (drop > 0) this.entries.splice(0, drop);
    // Sim rate over the last second or so of buffer time.
    let k = this.entries.length - 2;
    while (k > 0 && w - this.entries[k].w < 1) k--;
    const span = w - this.entries[k].w;
    if (span > 0.15) {
      const measured = (frame.t - this.entries[k].frame.t) / span;
      this.rate = this.rate > 0 ? this.rate + (measured - this.rate) * RATE_SMOOTHING : measured;
    }
  }

  /**
   * How far behind the newest frame the live view runs, wall seconds: about
   * 1.75 frame intervals, plus room for uneven arrivals and for sim time that
   * arrives in bursts, bounded.
   */
  private delay(): number {
    const bursts = this.rate > 0 ? (1.5 * this.simJitter) / this.rate : 0;
    return clamp(DELAY_INTERVALS * this.interval + this.jitter + bursts, MIN_DELAY_S, MAX_DELAY_S);
  }

  private advance(now: number): void {
    if (now <= this.clockAt) return;
    const dt = clamp((now - this.clockAt) / 1000, 0, 0.25);
    this.clockAt = now;
    if (this.entries.length === 0) {
      this.display = this.latest;
      return;
    }
    const first = this.entries[0].frame.t;
    const newest = this.newest().frame.t;
    const reduce = prefersReducedMotion();
    let t: number;
    if (this.mode === "live") {
      const rate = this.latest?.running ? this.rate : 0;
      const delay = this.delay() * rate;
      const target = newest - delay;
      if (!Number.isFinite(this.liveT) || Math.abs(target - this.liveT) > Math.max(this.rate, 1) * 1.5) this.liveT = target;
      else {
        // Run at the measured rate; correct only drift beyond a dead band, so
        // bursts of sim time do not show as changes of speed. Paused (rate 0),
        // the band is zero and the view eases onto the last frame.
        this.liveT += rate * dt;
        const err = target - this.liveT;
        const band = DEAD_BAND * delay;
        if (Math.abs(err) > band) this.liveT += (err - Math.sign(err) * band) * (1 - Math.exp(-dt / LIVE_EASE_S));
      }
      this.liveT = clamp(this.liveT, first, newest);
      t = this.liveT;
    } else {
      if (this.replayPlaying) {
        this.replayW += dt;
        if (this.replayW >= this.newest().w) {
          // Caught up with the newest frame: carry on live.
          this.goLive();
          this.display = this.frameAtT(newest);
          return;
        }
      }
      const target = this.tAtW(this.replayW);
      if (!Number.isFinite(this.replayT) || reduce) this.replayT = target;
      else this.replayT += (target - this.replayT) * (1 - Math.exp(-dt / REPLAY_EASE_S));
      this.replayT = clamp(this.replayT, first, newest);
      t = this.replayT;
    }
    this.display = this.frameAtT(t);
  }

  /** Index of the last entry with value <= x (by sim time or buffer time). */
  private floorIndex(x: number, of: (e: Entry) => number): number {
    let lo = 0;
    let hi = this.entries.length - 1;
    if (x <= of(this.entries[0])) return 0;
    if (x >= of(this.entries[hi])) return hi;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (of(this.entries[mid]) <= x) lo = mid;
      else hi = mid;
    }
    return lo;
  }

  private frameAtT(t: number): SimFrame {
    const i = this.floorIndex(t, (e) => e.frame.t);
    const a = this.entries[i].frame;
    const b = this.entries[Math.min(i + 1, this.entries.length - 1)].frame;
    if (this.key.a === a && this.key.b === b && this.key.t === t && this.display) return this.display;
    this.key = { a, b, t };
    return a === b ? a : interpolateFrame(a, b, t);
  }

  private tAtW(w: number): number {
    const i = this.floorIndex(w, (e) => e.w);
    const a = this.entries[i];
    const b = this.entries[Math.min(i + 1, this.entries.length - 1)];
    if (b.w <= a.w) return a.frame.t;
    return a.frame.t + ((clamp(w, a.w, b.w) - a.w) / (b.w - a.w)) * (b.frame.t - a.frame.t);
  }

  private wAtT(t: number): number {
    const i = this.floorIndex(t, (e) => e.frame.t);
    const a = this.entries[i];
    const b = this.entries[Math.min(i + 1, this.entries.length - 1)];
    if (b.frame.t <= a.frame.t) return a.w;
    return a.w + ((clamp(t, a.frame.t, b.frame.t) - a.frame.t) / (b.frame.t - a.frame.t)) * (b.w - a.w);
  }

  private publish(now: number): void {
    if (!this.urgent && now - this.publishedAt < PUBLISH_MS) return;
    const { connection, config } = simStore.getSnapshot();
    const history = this.entries.length > 1 ? this.newest().w - this.entries[0].w : 0;
    const behind = this.mode === "replay" && this.entries.length > 0 ? Math.max(0, this.newest().w - this.replayW) : 0;
    const prev = this.snapshot;
    const changed =
      prev.connection !== connection ||
      prev.config !== config ||
      prev.live !== this.latest ||
      prev.frame !== this.display ||
      prev.mode !== this.mode ||
      prev.replayPlaying !== this.replayPlaying ||
      Math.abs(prev.history - history) >= 0.25 ||
      Math.abs(prev.behind - behind) >= 0.05;
    this.urgent = false;
    if (!changed) return;
    this.publishedAt = now;
    this.snapshot = { connection, config, live: this.latest, frame: this.display, mode: this.mode, replayPlaying: this.replayPlaying, history, behind };
    this.listeners.forEach((listener) => listener());
  }
}

export const playback = new Playback();

/** Object.is, or two arrays with Object.is-equal elements. */
function same(a: unknown, b: unknown): boolean {
  if (Object.is(a, b)) return true;
  if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
  return a.every((x, i) => Object.is(x, b[i]));
}

/** Equal when both objects have the same keys with equal values (arrays compared element by element). */
export function shallowEqual<T>(a: T, b: T): boolean {
  if (same(a, b)) return true;
  if (typeof a !== "object" || typeof b !== "object" || a === null || b === null) return false;
  const ka = Object.keys(a) as (keyof T)[];
  if (ka.length !== Object.keys(b).length) return false;
  return ka.every((k) => Object.prototype.hasOwnProperty.call(b, k) && same(a[k], b[k]));
}

/**
 * A slice of the console state (connection, config, frames, replay). The
 * component re-renders only when the selected value changes (by `equal`,
 * Object.is by default; pass shallowEqual for an object of fields), not on
 * every published frame. Select the formatted text a component shows, not
 * the raw numbers, so it renders only when what is on screen changes.
 */
export function useConsoleSelect<T>(select: (s: ConsoleSnapshot) => T, equal: (a: T, b: T) => boolean = Object.is): T {
  const selectRef = useRef(select);
  selectRef.current = select;
  const cache = useRef<{ snapshot: ConsoleSnapshot; value: T } | null>(null);
  const getSelected = (): T => {
    const snapshot = playback.getSnapshot();
    const cached = cache.current;
    if (cached && cached.snapshot === snapshot) return cached.value;
    const value = selectRef.current(snapshot);
    if (cached && equal(cached.value, value)) {
      cached.snapshot = snapshot;
      return cached.value;
    }
    cache.current = { snapshot, value };
    return value;
  };
  return useSyncExternalStore(playback.subscribe, getSelected);
}
