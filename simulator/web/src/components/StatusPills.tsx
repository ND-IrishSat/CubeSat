import { Pill } from "@/components/ui/pill";
import type { SimFrame } from "@/lib/api";
import { deriveStatus } from "@/lib/status";

/** One pill per subsystem, derived from the current frame. */
export function StatusPills({ frame }: { frame: SimFrame | null }) {
  return (
    <section className="panel">
      <h2 className="engraved">Status</h2>
      <div className="cluster gap-2" role="group" aria-label="Status">
        {deriveStatus(frame).map((status) => (
          <Pill key={status.key} tone={status.tone}>
            {status.label}
          </Pill>
        ))}
      </div>
    </section>
  );
}
