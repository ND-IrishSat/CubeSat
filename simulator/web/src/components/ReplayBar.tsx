import { useEffect, useRef, type CSSProperties, type KeyboardEvent, type PointerEvent } from "react";
import { send } from "@/lib/commands";
import { fmt, missionClock } from "@/lib/format";
import { playback, REPLAY_WINDOW_S, shallowEqual, useConsoleSelect, type ViewMode } from "@/lib/playback";
import { simStore } from "@/lib/sim-store";
import { clamp } from "@/lib/utils";

interface ReplayBarProps {
  online: boolean;
  mode: ViewMode;
}

/** Seconds a key press moves the playhead (Page Up / Page Down: the larger step). */
const STEP_S = 1;
const PAGE_S = 10;
/** Less history than this and there is nothing to scrub. */
const MIN_HISTORY_S = 0.5;

/**
 * Scrub bar over the last minute. Grabbing it pauses the simulator and shows
 * the buffered frame at the playhead everywhere on the console; the play key
 * plays the replay forward (going live when it catches up) and the Live key
 * jumps straight back. View only: the run is not rewound.
 */
export function ReplayBar({ online, mode }: ReplayBarProps) {
  const trackRef = useRef<HTMLDivElement | null>(null);
  const replay = mode === "replay";
  // Wall seconds in the buffer (whole seconds while live, where only the count shows),
  // wall seconds the playhead is behind live, and the playhead's mission time.
  const { history, behind, clock, hasHistory } = useConsoleSelect(
    (s) => ({
      history: s.mode === "replay" ? s.history : Math.round(s.history),
      behind: s.behind,
      clock: s.mode === "replay" ? missionClock(s.frame?.t_rel) : "",
      hasHistory: s.history >= MIN_HISTORY_S,
    }),
    shallowEqual,
  );
  const usable = online && hasHistory;
  const position = replay && history > 0 ? clamp(1 - behind / history, 0, 1) : 1;

  /** Enter replay (pausing a running simulator). False when there is nothing to replay. */
  const begin = (): boolean => {
    if (!usable) return false;
    if (replay) return true;
    if (!playback.enterReplay()) return false;
    if (simStore.getFrame()?.running) void send({ cmd: "pause" });
    return true;
  };

  const scrubToPointer = (clientX: number) => {
    const rect = trackRef.current?.getBoundingClientRect();
    if (!rect || rect.width === 0) return;
    // The knob's center runs from half a knob in from each end.
    const knob = 22;
    const f = clamp((clientX - rect.left - knob / 2) / Math.max(1, rect.width - knob), 0, 1);
    playback.scrubTo((1 - f) * playback.getSnapshot().history);
  };

  const onPointerDown = (e: PointerEvent<HTMLDivElement>) => {
    if (e.button !== 0 || !begin()) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    e.currentTarget.focus();
    scrubToPointer(e.clientX);
  };
  const onPointerMove = (e: PointerEvent<HTMLDivElement>) => {
    if (e.currentTarget.hasPointerCapture(e.pointerId)) scrubToPointer(e.clientX);
  };

  const onKeyDown = (e: KeyboardEvent<HTMLDivElement>) => {
    const moves: Record<string, number | "start" | "end"> = {
      ArrowLeft: STEP_S,
      ArrowDown: STEP_S,
      ArrowRight: -STEP_S,
      ArrowUp: -STEP_S,
      PageDown: PAGE_S,
      PageUp: -PAGE_S,
      Home: "start",
      End: "end",
    };
    const move = moves[e.key];
    if (move === undefined) return;
    e.preventDefault();
    // Moving forward or to the end while live changes nothing; only going back starts a replay.
    if (!replay && (move === "end" || (typeof move === "number" && move < 0))) return;
    if (!begin()) return;
    const { history: buffered, behind: current } = playback.getSnapshot();
    playback.scrubTo(move === "start" ? buffered : move === "end" ? 0 : (replay ? current : 0) + move);
  };

  const behindText = `−${fmt(behind, 1)} s`;
  const valueText = !usable
    ? "No replay yet"
    : replay
      ? `${clock}, ${fmt(behind, 1)} seconds behind live`
      : "Live";

  return (
    <div className="replay" data-mode={mode} style={{ "--f": position } as CSSProperties}>
      <span className="control-label" id="replay-label">
        Replay
      </span>
      <div
        ref={trackRef}
        className="replay-track"
        role="slider"
        tabIndex={usable ? 0 : -1}
        aria-labelledby="replay-label"
        aria-orientation="horizontal"
        aria-disabled={!usable}
        aria-valuemin={-Math.round(history)}
        aria-valuemax={0}
        aria-valuenow={-Math.round(behind * 10) / 10}
        aria-valuetext={valueText}
        title={usable ? `Drag back through the last ${Math.round(Math.min(history, REPLAY_WINDOW_S))} s (pauses the run)` : undefined}
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onKeyDown={onKeyDown}
      >
        <span className="replay-groove well" aria-hidden="true">
          <span className="replay-fill" />
          <ModeTimeline />
        </span>
        <span className="replay-thumb" aria-hidden="true" />
      </div>
      <output className="lcd replay-readout num" aria-hidden="true">
        {!usable ? (
          <span className="replay-dim">No history yet</span>
        ) : replay ? (
          <>
            <b>{clock}</b>
            <span>{behindText}</span>
          </>
        ) : (
          <>
            <b>Live</b>
            <span className="replay-dim">{Math.round(history)} s buffered</span>
          </>
        )}
      </output>
    </div>
  );
}

/** Knob diameter [px] (matches --knob in index.css): the playhead's center runs from half a knob in from each end. */
const KNOB_PX = 22;
/** A mode run is drawn at least this wide [px], so a GPS fix or a momentum dump stays visible at 500x. */
const MIN_RUN_PX = 4;
/** Redraws per second (the buffer slides slowly; a full redraw is cheap). */
const TIMELINE_HZ = 8;
/** Opacity of the part of the buffer after the replay playhead. */
const AFTER_PLAYHEAD_ALPHA = 0.3;

/**
 * The buffer colored by the mode it was in (the sub-mode while
 * OPERATIONAL), on the same scale as the knob. Colors are the --mode-* tokens,
 * which the mode lamps show as swatches. In replay, the part after the
 * playhead is faded.
 */
function ModeTimeline() {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    const ctx = canvas?.getContext("2d");
    if (!canvas || !ctx) return;
    let width = 0;
    let height = 0;
    let last = 0;
    let dirty = true;

    const resize = () => {
      const ratio = Math.min(window.devicePixelRatio || 1, 2);
      width = canvas.clientWidth;
      height = canvas.clientHeight;
      canvas.width = Math.max(1, Math.round(width * ratio));
      canvas.height = Math.max(1, Math.round(height * ratio));
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
      dirty = true;
    };
    const observer = new ResizeObserver(resize);
    observer.observe(canvas);
    resize();

    const draw = () => {
      ctx.clearRect(0, 0, width, height);
      const data = playback.modeRuns();
      if (!data || width <= KNOB_PX || data.newest <= data.first) return;
      const { first, newest, runs } = data;
      const span = newest - first;
      const x = (w: number) => KNOB_PX / 2 + ((w - first) / span) * (width - KNOB_PX);
      const style = getComputedStyle(canvas);
      const colors = new Map<string, string>();
      const color = (key: string) => {
        let c = colors.get(key);
        if (c === undefined) {
          c = style.getPropertyValue(`--mode-${key}`).trim() || style.getPropertyValue("--idle").trim() || "#888";
          colors.set(key, c);
        }
        return c;
      };
      // Pixel extents, the ends stretched to the groove's edges; short runs widened about their middle.
      const boxes = runs.map((run, i) => {
        let a = i === 0 ? 0 : x(run.from);
        let b = i === runs.length - 1 ? width : x(run.to);
        if (b - a < MIN_RUN_PX) {
          const mid = (a + b) / 2;
          a = Math.max(0, mid - MIN_RUN_PX / 2);
          b = Math.min(width, a + MIN_RUN_PX);
        }
        return { key: run.key, a, b };
      });
      // Long runs first, so a widened short run is drawn on top of its neighbors.
      boxes.sort((p, q) => q.b - q.a - (p.b - p.a));
      const snapshot = playback.getSnapshot();
      const playhead = snapshot.mode === "replay" ? x(newest - snapshot.behind) : width;
      for (const { key, a, b } of boxes) {
        ctx.fillStyle = color(key);
        if (a < playhead) {
          ctx.globalAlpha = 1;
          ctx.fillRect(a, 0, Math.min(b, playhead) - a, height);
        }
        if (b > playhead) {
          ctx.globalAlpha = AFTER_PLAYHEAD_ALPHA;
          ctx.fillRect(Math.max(a, playhead), 0, b - Math.max(a, playhead), height);
        }
      }
      ctx.globalAlpha = 1;
    };

    const stop = playback.onTick((now) => {
      if (!dirty && now - last < 1000 / TIMELINE_HZ) return;
      last = now;
      dirty = false;
      draw();
    });
    // Theme switches change the --mode-* colors.
    const themeObserver = new MutationObserver(() => (dirty = true));
    themeObserver.observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
    return () => {
      stop();
      observer.disconnect();
      themeObserver.disconnect();
    };
  }, []);

  return <canvas ref={canvasRef} className="replay-modes" />;
}
