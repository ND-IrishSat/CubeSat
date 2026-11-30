import { BarGauge } from "@/components/ui/bar-gauge";
import { Pill } from "@/components/ui/pill";
import type { SimConfig, SimFrame } from "@/lib/api";
import { DASH, fmt } from "@/lib/format";
import { saturatedWheels } from "@/lib/status";

function scaleLabel(rpm: number): string {
  return rpm >= 1000 ? `${+(rpm / 1000).toFixed(1)}k` : String(rpm);
}

/** One LED ladder per reaction wheel, plus and minus the speed limit. */
export function WheelGauges({ config, frame }: { config: SimConfig | null; frame: SimFrame | null }) {
  const max = config?.spacecraft.wheel_max_rpm ?? 0;
  const count = frame?.wheel_rpm.length ?? 3;
  const saturated = frame ? saturatedWheels(frame) : [];
  return (
    <section className="panel">
      <h2 className="engraved">Reaction wheels · rpm</h2>
      <div className="meters" style={{ gridTemplateColumns: `auto repeat(${count}, minmax(0, 1fr))` }}>
        <div className="scale" aria-hidden="true">
          <span>{max ? `+${scaleLabel(max)}` : "+"}</span>
          <span>0</span>
          <span>{max ? `−${scaleLabel(max)}` : "−"}</span>
        </div>
        {Array.from({ length: count }, (_, i) => {
          const rpm = frame?.wheel_rpm[i];
          return (
            <div className="meter" key={i}>
              W{i + 1}
              <BarGauge orientation="vertical" value={rpm !== undefined && max ? rpm / max : null} alert={saturated.includes(i)} />
              <output className="num" aria-label={`Wheel ${i + 1} speed, rpm`}>
                {rpm === undefined ? DASH : fmt(Math.round(rpm), 0)}
              </output>
            </div>
          );
        })}
      </div>
      <div className="mt-3 flex min-h-[27px] items-center" role="status">
        {saturated.length > 0 && <Pill tone="danger">Saturated · {saturated.map((i) => `W${i + 1}`).join(", ")}</Pill>}
      </div>
    </section>
  );
}
