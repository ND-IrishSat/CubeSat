import { clamp, cn } from "@/lib/utils";

interface BarGaugeProps {
  /** Signed fraction of full scale, -1 to 1. Zero is the center line. */
  value: number | null;
  orientation: "vertical" | "horizontal";
  /** Paint the lit segments in the alert color. */
  alert?: boolean;
  className?: string;
}

/**
 * Bipolar LED ladder in a squared slot. Segments are squared 4px bars; the lit
 * run grows from the center line toward + or -. The lit ladder is always full
 * length and only its clip changes, so segments stay registered with the
 * ghost ladder behind them.
 */
function BarGauge({ value, orientation, alert, className }: BarGaugeProps) {
  const f = clamp(value ?? 0, -1, 1);
  const rest = `${(1 - Math.abs(f)) * 50}%`;
  const clip =
    orientation === "vertical"
      ? f >= 0
        ? `inset(${rest} 0 50% 0)`
        : `inset(50% 0 ${rest} 0)`
      : f >= 0
        ? `inset(0 ${rest} 0 50%)`
        : `inset(0 50% 0 ${rest})`;
  return (
    <div data-slot="bar-gauge" data-alert={alert ? "true" : undefined} aria-hidden="true" className={cn("slot", orientation === "vertical" ? "slot-v" : "slot-h", className)}>
      <span className="ladder ladder-ghost" />
      <span className="ladder-glow">
        <span className="ladder ladder-fill" style={{ clipPath: clip }} />
      </span>
      <span className="slot-zero" />
    </div>
  );
}

export { BarGauge };
