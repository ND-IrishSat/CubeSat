import { Lcd } from "@/components/ui/lcd";
import type { SimFrame } from "@/lib/api";
import { DASH, withUnit } from "@/lib/format";
import { ON_TARGET_DEG } from "@/lib/status";

const FULL_SCALE_DEG = 10;
const SWEEP_START = -135;
const DEG_PER_UNIT = 270 / FULL_SCALE_DEG;
const C = 75;

function polar(value: number, radius: number): [number, number] {
  const a = ((SWEEP_START + value * DEG_PER_UNIT) * Math.PI) / 180;
  return [C + Math.sin(a) * radius, C - Math.cos(a) * radius];
}

const TICKS = Array.from({ length: FULL_SCALE_DEG + 1 }, (_, k) => {
  const major = k % 5 === 0;
  const [x1, y1] = polar(k, major ? 50 : 54);
  const [x2, y2] = polar(k, 60);
  const [tx, ty] = polar(k, 40);
  return { k, major, x1, y1, x2, y2, tx, ty: ty + 3 };
});
const [ARC_X1, ARC_Y1] = polar(0, 61);
const [ARC_X2, ARC_Y2] = polar(ON_TARGET_DEG, 61);

/** Pointing error on a 0 to 10 degree dial (the needle pegs at 10), with the aim and body-rate readouts. */
export function PointingDial({ frame }: { frame: SimFrame | null }) {
  const err = frame?.err_deg ?? null;
  const angle = SWEEP_START + Math.min(Math.max(err ?? 0, 0), FULL_SCALE_DEG) * DEG_PER_UNIT;
  const label = err === null ? "Pointing error: no target" : `Pointing error ${err.toFixed(2)} degrees`;
  return (
    <section className="panel">
      <h2 className="engraved">Pointing error</h2>
      <div className="dialrow">
        <div className="dial">
          <svg viewBox="0 0 150 150" role="img" aria-label={`${label}. Dial from 0 to 10 degrees.`}>
            <g className="dial-ticks" strokeLinecap="round">
              {TICKS.map((t) => (
                <line key={t.k} x1={t.x1} y1={t.y1} x2={t.x2} y2={t.y2} strokeWidth={t.major ? 2 : 1} />
              ))}
            </g>
            {TICKS.filter((t) => t.major).map((t) => (
              <text key={t.k} x={t.tx} y={t.ty} textAnchor="middle" fontSize="10">
                {t.k}
              </text>
            ))}
            {/* green band: on target */}
            <path d={`M ${ARC_X1} ${ARC_Y1} A 61 61 0 0 1 ${ARC_X2} ${ARC_Y2}`} fill="none" stroke="var(--ok)" strokeWidth="4" strokeLinecap="round" />
            <text x="75" y="114" textAnchor="middle" fontSize="13" fontWeight="600" className="dial-value">
              {err === null ? DASH : withUnit(err, err < 10 ? 2 : 1, "°")}
            </text>
            <g className="dial-needle" style={{ transform: `rotate(${angle}deg)`, opacity: err === null ? 0.35 : 1 }}>
              <path d="M75 75 L75 22" strokeWidth="3" strokeLinecap="round" />
              <path d="M75 75 L75 90" strokeWidth="5" strokeLinecap="round" />
            </g>
            <circle cx="75" cy="75" r="8" fill="var(--gold-b)" stroke="var(--gold-a)" strokeWidth="1.5" />
          </svg>
        </div>
        <div className="readouts">
          <Lcd size="readout" label={frame?.aim_label ? `Aim · ${frame.aim_label}` : "Aim"} className="lcd-wrap">
            {withUnit(frame?.aim_deg, 2, "°")}
          </Lcd>
          <Lcd size="readout" label="Body rate">{withUnit(frame?.rate_dps, 2, " °/s")}</Lcd>
        </div>
      </div>
    </section>
  );
}
