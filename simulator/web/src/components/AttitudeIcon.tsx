import { useEffect, useRef, useState } from "react";
import type { SimConfig } from "@/lib/api";
import { DASH, withUnit } from "@/lib/format";
import { pointingReference, REFERENCE_LABEL } from "@/lib/reference";
import { playback, shallowEqual, useConsoleSelect } from "@/lib/playback";
import { onThemeChange } from "@/lib/theme";
import { AttitudeGlyph } from "./attitude/glyph";

/**
 * Inset in the corner of the orbit view: the satellite drawn at the desired
 * attitude (q_target), over a faint outline of where it is now (q).
 */
export function AttitudeIcon({ config }: { config: SimConfig | null }) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const glyphRef = useRef<AttitudeGlyph | null>(null);
  const [failed, setFailed] = useState(false);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    let glyph: AttitudeGlyph;
    try {
      glyph = new AttitudeGlyph({ canvas, getFrame: (now) => playback.frameAt(now), onTick: (tick) => playback.onTick(tick) });
    } catch {
      setFailed(true); // no WebGL
      return;
    }
    glyphRef.current = glyph;
    glyph.start();
    const stopWatching = onThemeChange(() => glyph.refreshColors());
    return () => {
      stopWatching();
      glyph.dispose();
      glyphRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (config) glyphRef.current?.setConfig(config);
  }, [config]);

  const { hasTarget, summary, caption } = useConsoleSelect(({ frame }) => {
    const hasTarget = frame?.q_target != null;
    const reference = pointingReference(frame);
    const aim = reference ? `, aimed at ${REFERENCE_LABEL[reference.kind]}` : "";
    return {
      hasTarget,
      summary: !frame
        ? "Desired attitude: no data"
        : hasTarget
          ? `Desired attitude${aim}, ${withUnit(frame.err_deg, 1, " degrees")} from the current attitude`
          : "Desired attitude: no target",
      caption: !frame ? DASH : hasTarget ? `Error ${withUnit(frame.err_deg, 1, "°")}` : "No target",
    };
  }, shallowEqual);

  if (failed) return null;

  return (
    <figure className="glyph" data-target={hasTarget} aria-label={summary} role="img">
      <canvas ref={canvasRef} aria-hidden="true" />
      <figcaption className="num">
        <span>Desired attitude</span>
        <b>{caption}</b>
      </figcaption>
    </figure>
  );
}
