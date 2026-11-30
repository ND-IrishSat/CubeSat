import { Fragment, useEffect, useRef, useState, type CSSProperties } from "react";
import { Led } from "@/components/ui/led";
import { Pill } from "@/components/ui/pill";
import type { ModeInfo, SimConfig, SubmodeInfo } from "@/lib/api";
import { DASH, fmt } from "@/lib/format";
import { shallowEqual, useConsoleSelect } from "@/lib/playback";

/** Layout placeholders while the config has not arrived (all lamps dark then). */
const PLACEHOLDER_MODES: ModeInfo[] = [
  { key: "BOOT", label: "Boot" },
  { key: "DETUMBLE", label: "Detumble" },
  { key: "ORIENT_TRANSITION", label: "Orient" },
  { key: "OPERATIONAL", label: "Operational" },
  { key: "SAFE", label: "Safe" },
];
const PLACEHOLDER_SUBMODES: SubmodeInfo[] = [
  { key: "SUN_POINT", label: "Sun point", detail: "" },
  { key: "MOMENTUM_DUMP", label: "Mom. Dump", detail: "" },
  { key: "GROUND_POINT", label: "Ground point", detail: "" },
  { key: "GPS_POINT", label: "GPS point", detail: "" },
];
const SAFE = "SAFE";

/** Sub-modes that show their share of the last orbit (frame.orbit_share_pct). */
const SHARE_KEYS = ["SUN_POINT", "MOMENTUM_DUMP", "GROUND_POINT", "GPS_POINT"];

/** Wall time [ms] a sub-mode's LED takes to fade after it ends (matches --afterglow in index.css). */
const AFTERGLOW_MS = 1600;

/** Color key for the replay bar's mode timeline: a thin bar in the mode's --mode-* color. */
function Swatch({ modeKey }: { modeKey: string }) {
  return <span className="mode-swatch" aria-hidden="true" style={{ "--swatch": `var(--mode-${modeKey})` } as CSSProperties} />;
}

/**
 * The sub-mode that just ended, for AFTERGLOW_MS. GPS point and momentum dump
 * last well under a second of wall time at high speed, so without this their
 * lamps would flash too briefly to see.
 */
function useJustEnded(submode: string | null | undefined): string | null {
  const previous = useRef(submode);
  const [ended, setEnded] = useState<string | null>(null);
  useEffect(() => {
    const before = previous.current;
    previous.current = submode;
    if (!before || before === submode) return;
    setEnded(before);
    const timer = window.setTimeout(() => setEnded((current) => (current === before ? null : current)), AFTERGLOW_MS);
    return () => window.clearTimeout(timer);
  }, [submode]);
  return ended === submode ? null : ended;
}

/** Readout for one sub-mode: the percent of the last orbit spent in it. */
function shareText(pct: number | undefined): string {
  return `${fmt(pct ?? 0, 1)}%`;
}

/** Spoken and tooltip form of the same readout. */
function shareDescription(label: string, text: string, periodS: number | undefined, coveredS: number | undefined): string {
  const window = periodS ? `${fmt(periodS / 60, 1)} min` : "one orbit";
  const partial = coveredS !== undefined && periodS !== undefined && coveredS < periodS - 1 ? ` (so far: ${fmt(coveredS / 60, 1)} min run)` : "";
  return `${label}: ${text} of the last orbit (${window})${partial}`;
}

/**
 * Mode flow: the flight software picks the mode, so these are indicators,
 * not controls. The main modes form a chain; the active one is pushed in with
 * a lit gold LED. The pointing sub-modes sit under OPERATIONAL, and SAFE is a
 * separate red lamp that lights only in SAFE. Each sub-mode carries a small
 * LCD: the percent of the last orbit (rolling) spent in it.
 */
export function ModeLights({ config }: { config: SimConfig | null }) {
  const { mode, submode, reason, stable, share, tRel } = useConsoleSelect(
    ({ frame }) => ({
      mode: frame?.mode,
      submode: frame?.submode,
      reason: frame?.reason,
      stable: frame?.stable === true,
      // Rounded as shown, so the panel re-renders only when a readout changes.
      share: SHARE_KEYS.map((key) => Math.round((frame?.orbit_share_pct?.[key] ?? 0) * 10) / 10),
      // Whole minutes run, for the "so far" note before a full orbit has run.
      tRel: Math.floor((frame?.t_rel ?? 0) / 60) * 60,
    }),
    shallowEqual,
  );
  const modes = config?.modes ?? PLACEHOLDER_MODES;
  const submodes = config?.submodes ?? PLACEHOLDER_SUBMODES;
  const periodS = config?.orbit.period_s;
  const chain = modes.filter((m) => m.key !== SAFE);
  const safe = modes.find((m) => m.key === SAFE) ?? { key: SAFE, label: "Safe" };
  const safeOn = mode === SAFE;
  const activeLabel = modes.find((m) => m.key === mode)?.label;
  const activeSub = submodes.find((s) => s.key === submode)?.label;
  const justEnded = useJustEnded(mode === "OPERATIONAL" ? submode : null);

  return (
    <section className="panel">
      <div className="panel-head">
        <h2 className="engraved">Mode · automatic</h2>
        <span className="lamp lamp-safe" data-on={safeOn} aria-label={`${safe.label}${safeOn ? " (active)" : ""}`} role="img">
          <Swatch modeKey={SAFE} />
          <Led color={safeOn ? "red" : "off"} />
          {safe.label}
        </span>
      </div>
      <p className="sr-only" role="status" aria-live="polite">
        {activeLabel ? `Mode: ${activeLabel}${activeSub ? `, ${activeSub}` : ""}` : "Mode: no data"}
      </p>
      <ol className="flow" aria-label="Flight modes (switch automatically)">
        {chain.map((m, i) => {
          const on = m.key === mode;
          return (
            <Fragment key={m.key}>
              {i > 0 && <li className="flow-arrow" aria-hidden="true">›</li>}
              <li className="mode-light" data-on={on} aria-current={on ? "step" : undefined}>
                {m.key !== "OPERATIONAL" && <Swatch modeKey={m.key} />}
                <Led color={on ? "gold" : "off"} />
                <span>{m.label}</span>
              </li>
            </Fragment>
          );
        })}
      </ol>
      <ul className="submodes" aria-label="Pointing modes in Operational, with the percent of the last orbit spent in each">
        {submodes.map((sub) => {
          const on = sub.key === submode;
          const index = SHARE_KEYS.indexOf(sub.key);
          const text = index >= 0 ? shareText(share[index]) : null;
          const description = text === null ? "" : shareDescription(sub.label, text, periodS, tRel);
          return (
            <li
              key={sub.key}
              className="lamp"
              data-on={on}
              data-recent={sub.key === justEnded}
              title={sub.detail || undefined}
              aria-current={on ? "true" : undefined}
            >
              <Swatch modeKey={sub.key} />
              {sub.key === justEnded ? (
                <span className="led-stack" key={`glow-${justEnded}`}>
                  <Led color="off" />
                  <Led color="gold" className="led-afterglow" />
                </span>
              ) : (
                <Led color={on ? "gold" : "off"} />
              )}
              <span className="lamp-label">{sub.label}</span>
              {text !== null && (
                <>
                  <span className="lcd num lamp-since" title={`${description}. The four add up to 100% once a full orbit has run in Operational.`} aria-hidden="true">
                    {text}
                  </span>
                  <span className="sr-only">, {description.slice(sub.label.length + 2)}</span>
                </>
              )}
            </li>
          );
        })}
      </ul>
      <div className="why-row">
        <p className="why">
          <span>Why:</span> {reason || DASH}
        </p>
        {stable && <Pill tone="ok">Stable</Pill>}
      </div>
    </section>
  );
}
