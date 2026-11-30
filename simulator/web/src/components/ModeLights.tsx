import { Fragment } from "react";
import { Led } from "@/components/ui/led";
import { Pill } from "@/components/ui/pill";
import type { ModeInfo, SimConfig, SimFrame, SubmodeInfo } from "@/lib/api";
import { DASH } from "@/lib/format";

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
  { key: "MOMENTUM_DUMP", label: "Momentum dump", detail: "" },
  { key: "GROUND_POINT", label: "Ground point", detail: "" },
  { key: "GPS_POINT", label: "GPS point", detail: "" },
];
const SAFE = "SAFE";

/**
 * Mode flow: the flight software picks the mode, so these are indicators,
 * not controls. The main modes form a chain; the active one is pushed in with
 * a lit gold LED. The pointing sub-modes sit under OPERATIONAL, and SAFE is a
 * separate red lamp that lights only in SAFE.
 */
export function ModeLights({ config, frame }: { config: SimConfig | null; frame: SimFrame | null }) {
  const modes = config?.modes ?? PLACEHOLDER_MODES;
  const submodes = config?.submodes ?? PLACEHOLDER_SUBMODES;
  const chain = modes.filter((m) => m.key !== SAFE);
  const safe = modes.find((m) => m.key === SAFE) ?? { key: SAFE, label: "Safe" };
  const safeOn = frame?.mode === SAFE;
  const activeLabel = modes.find((m) => m.key === frame?.mode)?.label;
  const activeSub = submodes.find((s) => s.key === frame?.submode)?.label;

  return (
    <section className="panel">
      <div className="panel-head">
        <h2 className="engraved">Mode · automatic</h2>
        <span className="lamp lamp-safe" data-on={safeOn} aria-label={`${safe.label}${safeOn ? " (active)" : ""}`} role="img">
          <Led color={safeOn ? "red" : "off"} />
          {safe.label}
        </span>
      </div>
      <p className="sr-only" role="status" aria-live="polite">
        {activeLabel ? `Mode: ${activeLabel}${activeSub ? `, ${activeSub}` : ""}` : "Mode: no data"}
      </p>
      <ol className="flow" aria-label="Flight modes (switch automatically)">
        {chain.map((mode, i) => {
          const on = mode.key === frame?.mode;
          return (
            <Fragment key={mode.key}>
              {i > 0 && <li className="flow-arrow" aria-hidden="true">›</li>}
              <li className="mode-light" data-on={on} aria-current={on ? "step" : undefined}>
                <Led color={on ? "gold" : "off"} />
                <span>{mode.label}</span>
              </li>
            </Fragment>
          );
        })}
      </ol>
      <ul className="submodes" aria-label="Pointing modes in Operational">
        {submodes.map((sub) => {
          const on = sub.key === frame?.submode;
          return (
            <li key={sub.key} className="lamp" data-on={on} title={sub.detail || undefined} aria-current={on ? "true" : undefined}>
              <Led color={on ? "gold" : "off"} />
              {sub.label}
            </li>
          );
        })}
      </ul>
      <div className="why-row">
        <p className="why">
          <span>Why:</span> {frame?.reason || DASH}
        </p>
        {frame?.stable && <Pill tone="ok">Stable</Pill>}
      </div>
    </section>
  );
}
