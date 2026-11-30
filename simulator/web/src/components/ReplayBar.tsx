import { useRef, type CSSProperties, type KeyboardEvent, type PointerEvent } from "react";
import type { SimFrame } from "@/lib/api";
import { send } from "@/lib/commands";
import { fmt, missionClock } from "@/lib/format";
import { playback, REPLAY_WINDOW_S, type ViewMode } from "@/lib/playback";
import { clamp } from "@/lib/utils";

interface ReplayBarProps {
  online: boolean;
  /** Newest frame as received (is the simulator running?). */
  live: SimFrame | null;
  /** The frame on screen (for the playhead's mission time). */
  frame: SimFrame | null;
  mode: ViewMode;
  /** Wall seconds in the buffer. */
  history: number;
  /** Wall seconds the playhead is behind live. */
  behind: number;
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
export function ReplayBar({ online, live, frame, mode, history, behind }: ReplayBarProps) {
  const trackRef = useRef<HTMLDivElement | null>(null);
  const replay = mode === "replay";
  const usable = online && history >= MIN_HISTORY_S;
  const position = replay && history > 0 ? clamp(1 - behind / history, 0, 1) : 1;

  /** Enter replay (pausing a running simulator). False when there is nothing to replay. */
  const begin = (): boolean => {
    if (!usable) return false;
    if (replay) return true;
    if (!playback.enterReplay()) return false;
    if (live?.running) void send({ cmd: "pause" });
    return true;
  };

  const scrubToPointer = (clientX: number) => {
    const rect = trackRef.current?.getBoundingClientRect();
    if (!rect || rect.width === 0) return;
    // The knob's center runs from half a knob in from each end.
    const knob = 22;
    const f = clamp((clientX - rect.left - knob / 2) / Math.max(1, rect.width - knob), 0, 1);
    playback.scrubTo((1 - f) * history);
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
    const current = replay ? behind : 0;
    playback.scrubTo(move === "start" ? history : move === "end" ? 0 : current + move);
  };

  const behindText = `−${fmt(behind, 1)} s`;
  const valueText = !usable
    ? "No replay yet"
    : replay
      ? `${missionClock(frame?.t_rel)}, ${fmt(behind, 1)} seconds behind live`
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
        </span>
        <span className="replay-thumb" aria-hidden="true" />
      </div>
      <output className="lcd replay-readout num" aria-hidden="true">
        {!usable ? (
          <span className="replay-dim">No history yet</span>
        ) : replay ? (
          <>
            <b>{missionClock(frame?.t_rel)}</b>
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
