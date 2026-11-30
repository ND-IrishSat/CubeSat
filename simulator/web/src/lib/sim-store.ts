// One store owns the connection to the simulator: it fetches /api/config
// (retrying until it answers), follows /api/stream, and drops to "offline"
// with no frame when either goes away. Nothing here invents data.

import { useSyncExternalStore } from "react";
import { API, fetchConfig, isFrame, type SimConfig, type SimFrame } from "./api";

export type Connection = "connecting" | "online" | "offline";

export interface SimSnapshot {
  connection: Connection;
  config: SimConfig | null;
}

const RETRY_MS = 2000;
/** The stream sends about 5 frames a second even while paused. */
const STALE_MS = 4000;

const sleep = (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms));

class SimStore {
  private snapshot: SimSnapshot = { connection: "connecting", config: null };
  private latest: SimFrame | null = null;
  private listeners = new Set<() => void>();
  private frameListeners = new Set<(frame: SimFrame | null, at: number) => void>();
  private notifyQueued = false;
  private generation = 0;
  private source: EventSource | null = null;

  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  getSnapshot = (): SimSnapshot => this.snapshot;

  /** The newest frame as received. The console shows frames through playback.ts, not this. */
  getFrame(): SimFrame | null {
    return this.latest;
  }

  /**
   * Called with every frame as it arrives (with its arrival time,
   * performance.now()), and with null when the simulator goes offline.
   * Returns a function that stops the calls.
   */
  onFrame(listener: (frame: SimFrame | null, at: number) => void): () => void {
    this.frameListeners.add(listener);
    return () => this.frameListeners.delete(listener);
  }

  /** Start the connect loop. Returns a function that stops it. */
  start(): () => void {
    const generation = ++this.generation;
    void this.run(generation);
    return () => {
      if (this.generation === generation) this.generation++;
      this.source?.close();
      this.source = null;
    };
  }

  private async run(generation: number): Promise<void> {
    const alive = () => this.generation === generation;
    while (alive()) {
      let config: SimConfig;
      try {
        config = await fetchConfig();
      } catch {
        if (!alive()) return;
        this.goOffline();
        await sleep(RETRY_MS);
        continue;
      }
      if (!alive()) return;
      this.set({ ...this.snapshot, config });
      await this.follow(alive);
      if (!alive()) return;
      this.goOffline();
      await sleep(RETRY_MS);
    }
  }

  /** Follow the stream until it errors or goes quiet. */
  private follow(alive: () => boolean): Promise<void> {
    return new Promise<void>((resolve) => {
      const source = new EventSource(API.stream);
      this.source = source;
      let lastMessage = performance.now();
      const finish = () => {
        clearInterval(watchdog);
        source.close();
        if (this.source === source) this.source = null;
        resolve();
      };
      const watchdog = setInterval(() => {
        if (!alive() || performance.now() - lastMessage > STALE_MS) finish();
      }, 1000);
      source.onmessage = (event: MessageEvent<string>) => {
        let parsed: unknown;
        try {
          parsed = JSON.parse(event.data);
        } catch {
          return;
        }
        if (!isFrame(parsed)) return;
        lastMessage = performance.now();
        this.latest = parsed;
        this.frameListeners.forEach((listener) => listener(parsed, lastMessage));
        this.queueNotify();
      };
      source.onerror = finish;
    });
  }

  private goOffline(): void {
    this.latest = null;
    const at = performance.now();
    this.frameListeners.forEach((listener) => listener(null, at));
    this.set({ connection: "offline", config: this.snapshot.config });
  }

  /**
   * Coalesce frames so listeners hear at most once per animation frame. Only
   * the connection matters to them (frames reach playback.ts through
   * onFrame), so once online, frames do not notify at all.
   */
  private queueNotify(): void {
    if (this.notifyQueued || this.snapshot.connection === "online") return;
    this.notifyQueued = true;
    requestAnimationFrame(() => {
      this.notifyQueued = false;
      if (this.latest) this.set({ connection: "online", config: this.snapshot.config });
    });
  }

  private set(next: SimSnapshot): void {
    this.snapshot = next;
    this.listeners.forEach((listener) => listener());
  }
}

export const simStore = new SimStore();

export function useSim(): SimSnapshot {
  return useSyncExternalStore(simStore.subscribe, simStore.getSnapshot);
}
