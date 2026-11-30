import { useState } from "react";
import { Lcd } from "@/components/ui/lcd";
import { axisNumber, DecadeRange, drawTimeGrid, type GraphContext, type Plot, Series, snap, spanLabel, strokeSeries, TimeWindow, useGraphCanvas } from "@/lib/graph";
import { DASH, fmt, withUnit } from "@/lib/format";
import { playback, shallowEqual, useConsoleSelect } from "@/lib/playback";
import { ON_TARGET_DEG } from "@/lib/status";

/** Canvas layout, CSS px. */
const GUTTER = 36;
const PAD_R = 6;
const ERR_TOP = 6;
const ERR_BOTTOM = 62;
const RATE_TOP = 74;
const RATE_BOTTOM = 110;
const LABEL_Y = 122;

interface State {
  win: TimeWindow;
  err: DecadeRange;
  rate: DecadeRange;
  es: Series;
  rs: Series;
  shownWindow: number;
}

function newState(): State {
  return {
    win: new TimeWindow(),
    // Pointing error: log scale, bottom 0.01° or 0.1°, top 10°, 100° or 180°.
    err: new DecadeRange(-2, -1, 1, Math.log10(180)),
    // Body rate: log scale, bottom 0.001 to 0.1 °/s, top 1 to 100 °/s.
    rate: new DecadeRange(-3, -1, 0, 2),
    es: new Series(),
    rs: new Series(),
    shownWindow: 0,
  };
}

function strip(g: GraphContext, p: Plot, range: DecadeRange, top: number, bottom: number): void {
  const { ctx, dpr } = g;
  ctx.strokeStyle = g.color("--graph-grid");
  ctx.lineWidth = 1 / dpr;
  ctx.beginPath();
  ctx.moveTo(p.x0, snap(top, dpr));
  ctx.lineTo(p.x1, snap(top, dpr));
  ctx.moveTo(p.x0, snap(bottom, dpr));
  ctx.lineTo(p.x1, snap(bottom, dpr));
  ctx.stroke();
  ctx.fillStyle = g.color("--graph-text");
  ctx.font = `600 9.5px ${g.color("--font-mono-stack")}`;
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  const lo = Math.ceil(range.lo);
  const hi = Math.floor(range.hi + 1e-9);
  const labelY = (d: number) => Math.min(Math.max(range.y(10 ** d, top, bottom), top + 4), bottom - 4);
  ctx.beginPath();
  for (let d = lo; d <= hi; d++) {
    const y = range.y(10 ** d, top, bottom);
    if (y > top + 0.5 && y < bottom - 0.5) {
      ctx.moveTo(p.x0, snap(y, dpr));
      ctx.lineTo(p.x1, snap(y, dpr));
    }
  }
  ctx.stroke();
  // Label the two ends, then 1 (the on-target line in the error strip), then
  // the other decades, each only where it clears the labels already placed.
  const placed: number[] = [];
  const order = [lo, hi, 0, ...Array.from({ length: Math.max(0, hi - lo - 1) }, (_, k) => lo + 1 + k)];
  for (const d of order) {
    if (d < lo || d > hi) continue;
    const y = labelY(d);
    if (placed.some((q) => Math.abs(q - y) < 11)) continue;
    placed.push(y);
    ctx.fillText(axisNumber(10 ** d), p.x0 - 4, y);
  }
}

/** Strip caption, haloed in the face color so it reads over a trace. */
function caption(g: GraphContext, p: Plot, text: string, top: number): void {
  const { ctx } = g;
  ctx.font = `600 9.5px ${g.color("--font-mono-stack")}`;
  ctx.textAlign = "left";
  ctx.textBaseline = "top";
  ctx.strokeStyle = g.color("--face-hi");
  ctx.lineWidth = 3;
  ctx.lineJoin = "round";
  ctx.strokeText(text, p.x0 + 4, top + 3);
  ctx.fillStyle = g.color("--graph-text");
  ctx.fillText(text, p.x0 + 4, top + 3);
}

/**
 * Pointing error and body rate as stacked strip charts over the buffered
 * history (log scales), with the current values on LCDs and the aim.
 */
export function PointingGraph() {
  const [s] = useState(newState);

  const ref = useGraphCanvas((g) => {
    const { ctx, w } = g;
    s.es.reset();
    s.rs.reset();
    const span = playback.visitHistory(-Infinity, (f) => {
      s.es.push(f.t, f.err_deg ?? NaN);
      s.rs.push(f.t, f.rate_dps);
    });
    if (!span) return;
    const window = s.win.update(span.newest - span.first);
    s.shownWindow = window;
    const p: Plot = { x0: GUTTER, x1: w - PAD_R, end: span.shown, window };
    const from = span.shown - window;
    let eMin = Infinity, eMax = 0, rMin = Infinity, rMax = 0;
    for (let i = 0; i < s.es.n; i++) {
      if (s.es.t[i] < from) continue;
      const e = s.es.v[i];
      if (e > 0) {
        if (e < eMin) eMin = e;
        if (e > eMax) eMax = e;
      }
      const r = s.rs.v[i];
      if (r > 0) {
        if (r < rMin) rMin = r;
        if (r > rMax) rMax = r;
      }
    }
    s.err.update(eMin, eMax);
    s.rate.update(rMin, rMax);

    // On-target band under 1°.
    const yOn = s.err.y(ON_TARGET_DEG, ERR_TOP, ERR_BOTTOM);
    ctx.fillStyle = g.color("--graph-ok-band");
    ctx.fillRect(p.x0, yOn, p.x1 - p.x0, ERR_BOTTOM - yOn);

    drawTimeGrid(g, p, ERR_TOP, RATE_BOTTOM, LABEL_Y);
    strip(g, p, s.err, ERR_TOP, ERR_BOTTOM);
    strip(g, p, s.rate, RATE_TOP, RATE_BOTTOM);

    const ink = g.color("--gauge-ink");
    strokeSeries(g, p, s.es, (v) => s.err.y(v, ERR_TOP, ERR_BOTTOM), ink, 1.75);
    strokeSeries(g, p, s.rs, (v) => s.rate.y(v, RATE_TOP, RATE_BOTTOM), ink, 1.5);
    caption(g, p, "error °", ERR_TOP);
    caption(g, p, "rate °/s", RATE_TOP);

    if (g.frame.err_deg === null) {
      ctx.fillStyle = g.color("--graph-text");
      ctx.font = `700 10px ${g.color("--font-body")}`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText("NO TARGET", p.x1 - 4, (ERR_TOP + ERR_BOTTOM) / 2);
    }
  });

  // The text on screen, so the panel re-renders only when a readout changes.
  const { errText, aimText, rateText, aim, label } = useConsoleSelect(({ frame }) => {
    const err = frame?.err_deg ?? null;
    const rate = frame?.rate_dps;
    const window = s.shownWindow ? spanLabel(s.shownWindow) : "";
    return {
      errText: err === null ? DASH : withUnit(err, err < 10 ? 2 : 1, "°"),
      aimText: withUnit(frame?.aim_deg, 2, "°"),
      rateText: withUnit(rate, rate !== undefined && rate < 0.1 ? 3 : 2, "°/s"),
      aim: frame?.aim_label || (frame ? "No target" : DASH),
      label: !frame
        ? "Pointing error and body rate graph: no data"
        : `Pointing error ${err === null ? "no target" : `${fmt(err, 2)} degrees`}, body rate ${fmt(rate, 3)} degrees per second${window ? `; graph of the last ${window} of sim time` : ""}.`,
    };
  }, shallowEqual);

  return (
    <section className="panel">
      <div className="panel-head">
        <h2 className="engraved">Pointing error</h2>
        <span className="graph-note graph-aim" title={aim}>{aim}</span>
      </div>
      <div className="graph-readouts graph-readouts-pointing">
        <Lcd size="readout" label="Error" className="lcd-big">
          {errText}
        </Lcd>
        <Lcd size="readout" label="Aim">
          {aimText}
        </Lcd>
        <Lcd size="readout" label="Body rate">{rateText}</Lcd>
      </div>
      <canvas ref={ref} className="graph" role="img" aria-label={label} />
    </section>
  );
}
