import { type CSSProperties, useState } from "react";
import { Lcd } from "@/components/ui/lcd";
import { Pill } from "@/components/ui/pill";
import type { SimConfig } from "@/lib/api";
import { axisNumber, drawTimeGrid, type Plot, Series, snap, spanLabel, strokeSeries, TimeWindow, useGraphCanvas } from "@/lib/graph";
import { DASH, fmt } from "@/lib/format";
import { playback, shallowEqual, useConsoleSelect } from "@/lib/playback";
import { saturatedWheels } from "@/lib/status";

/** Canvas layout, CSS px. */
const GUTTER = 36;
const PAD_R = 6;
const TOP = 6;
const BOTTOM = 78;
const LABEL_Y = 90;
/** Smallest half-range of the y axis, rpm. */
const FLOOR_RPM = 50;
/** Once the data needs this fraction of the wheel limit, the axis shows the limit itself. */
const SHOW_LIMIT_AT = 0.5;
const TRACES = ["--trace-w1", "--trace-w2", "--trace-w3"];

/** 1, 2, 5 x 10^n at or above x. */
function niceCeil(x: number): number {
  const p = 10 ** Math.floor(Math.log10(x));
  for (const m of [1, 2, 5, 10]) if (m * p >= x - 1e-9) return m * p;
  return 10 * p;
}

/**
 * Symmetric y half-range, rpm: fits the largest wheel speed in view with
 * headroom (at least 50 rpm), and switches to just past the wheel limit once
 * the speeds reach half of it, so the ±limit lines are on the graph. Widens at
 * once; narrows only when the speeds have dropped well inside. Reset per
 * playback epoch.
 */
class RpmRange {
  r = FLOOR_RPM;
  private epoch = -1;

  update(maxAbs: number, limit: number): number {
    if (playback.epoch !== this.epoch) {
      this.epoch = playback.epoch;
      this.r = FLOOR_RPM;
    }
    let want = niceCeil(Math.max(maxAbs * 1.2, FLOOR_RPM));
    if (limit > 0 && want >= limit * SHOW_LIMIT_AT) want = limit * 1.1;
    if (want > this.r || maxAbs * 1.2 < this.r * 0.4) this.r = want;
    return this.r;
  }
}

/**
 * Reaction wheel speeds as three traces over the buffered history, with the
 * zero line and the ±limit lines (when in range), and the current speeds on
 * LCDs in the trace colors.
 */
export function WheelGraph({ config }: { config: SimConfig | null }) {
  const [s] = useState(() => ({ win: new TimeWindow(), range: new RpmRange(), series: [new Series(), new Series(), new Series()], shownWindow: 0 }));
  const limit = config?.spacecraft.wheel_max_rpm ?? 0;

  const ref = useGraphCanvas((g) => {
    const { ctx, w, dpr } = g;
    const count = Math.min(g.frame.wheel_rpm.length, s.series.length);
    s.series.forEach((x) => x.reset());
    const span = playback.visitHistory(-Infinity, (f) => {
      for (let k = 0; k < count; k++) s.series[k].push(f.t, f.wheel_rpm[k] ?? NaN);
    });
    if (!span) return;
    const window = s.win.update(span.newest - span.first);
    s.shownWindow = window;
    const p: Plot = { x0: GUTTER, x1: w - PAD_R, end: span.shown, window };
    const from = span.shown - window;
    let maxAbs = 0;
    for (let k = 0; k < count; k++) {
      const x = s.series[k];
      for (let i = 0; i < x.n; i++) if (x.t[i] >= from && Math.abs(x.v[i]) > maxAbs) maxAbs = Math.abs(x.v[i]);
    }
    const r = s.range.update(maxAbs, limit);
    const yOf = (v: number) => {
      const c = Math.max(-r, Math.min(r, v));
      return TOP + ((r - c) / (2 * r)) * (BOTTOM - TOP);
    };

    drawTimeGrid(g, p, TOP, BOTTOM, LABEL_Y);
    ctx.lineWidth = 1 / dpr;
    ctx.strokeStyle = g.color("--graph-grid");
    ctx.beginPath();
    for (const y of [TOP, BOTTOM, yOf(r / 2), yOf(-r / 2)]) {
      ctx.moveTo(p.x0, snap(y, dpr));
      ctx.lineTo(p.x1, snap(y, dpr));
    }
    ctx.stroke();
    // Zero line.
    ctx.strokeStyle = g.color("--graph-zero");
    ctx.beginPath();
    ctx.moveTo(p.x0, snap(yOf(0), dpr));
    ctx.lineTo(p.x1, snap(yOf(0), dpr));
    ctx.stroke();

    const limitInView = limit > 0 && limit <= r;
    ctx.fillStyle = g.color("--graph-text");
    ctx.font = `600 9.5px ${g.color("--font-mono-stack")}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    const edge = limitInView ? limit : r;
    ctx.fillText(`+${axisNumber(edge)}`, p.x0 - 4, limitInView ? yOf(limit) : TOP + 4);
    ctx.fillText("0", p.x0 - 4, yOf(0));
    ctx.fillText(axisNumber(-edge), p.x0 - 4, limitInView ? yOf(-limit) : BOTTOM - 4);

    if (limitInView) {
      // Wheel speed limit: dashed lines at ±limit.
      ctx.save();
      ctx.strokeStyle = g.color("--danger");
      ctx.globalAlpha = 0.75;
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 1.25;
      ctx.beginPath();
      for (const v of [limit, -limit]) {
        ctx.moveTo(p.x0, snap(yOf(v), dpr));
        ctx.lineTo(p.x1, snap(yOf(v), dpr));
      }
      ctx.stroke();
      ctx.restore();
    } else if (limit > 0) {
      ctx.textAlign = "right";
      ctx.textBaseline = "top";
      ctx.fillText(`limit ±${axisNumber(limit)}`, p.x1 - 4, TOP + 3);
    }

    for (let k = 0; k < count; k++) strokeSeries(g, p, s.series[k], yOf, g.color(TRACES[k]), 1.6);
  });

  // The text on screen (whole rpm), so the panel re-renders only when a readout changes.
  const { texts, saturated, window, hasFrame } = useConsoleSelect(({ frame }) => {
    const count = frame?.wheel_rpm.length ?? 3;
    return {
      texts: Array.from({ length: count }, (_, i) => {
        const v = frame?.wheel_rpm[i];
        return v === undefined ? DASH : fmt(Math.round(v), 0);
      }),
      saturated: frame ? saturatedWheels(frame) : [],
      window: s.shownWindow ? spanLabel(s.shownWindow) : "",
      hasFrame: frame !== null,
    };
  }, shallowEqual);
  const count = texts.length;
  const label = !hasFrame
    ? "Reaction wheel speed graph: no data"
    : `Reaction wheel speeds, rpm: ${texts.map((v, i) => `W${i + 1} ${v === DASH ? "no data" : v}`).join(", ")}; limit ±${limit} rpm${saturated.length ? `; saturated ${saturated.map((i) => `W${i + 1}`).join(", ")}` : ""}${window ? `; graph of the last ${window} of sim time` : ""}.`;

  return (
    <section className="panel">
      <div className="panel-head">
        <h2 className="engraved">Reaction wheels · rpm</h2>
        <span className="graph-note" role="status">
          {saturated.length > 0 ? <Pill tone="danger">Saturated · {saturated.map((i) => `W${i + 1}`).join(", ")}</Pill> : window ? `sim time · last ${window}` : ""}
        </span>
      </div>
      <div className="graph-readouts" style={{ gridTemplateColumns: `repeat(${count}, minmax(0, 1fr))` }}>
        {texts.map((text, i) => (
          <Lcd key={i} size="readout" label={`W${i + 1}${saturated.includes(i) ? " · sat" : ""}`} className="lcd-trace" style={{ "--trace": `var(${saturated.includes(i) ? "--danger" : (TRACES[i] ?? "--gauge-ink")})` } as CSSProperties}>
            {text}
          </Lcd>
        ))}
      </div>
      <canvas ref={ref} className="graph graph-wheels" role="img" aria-label={label} />
    </section>
  );
}
