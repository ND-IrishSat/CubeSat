import { Pill } from "@/components/ui/pill";
import { useConsoleSelect } from "@/lib/playback";
import { deriveStatus, type Status } from "@/lib/status";

const sameStatus = (a: Status[], b: Status[]) =>
  a.length === b.length && a.every((s, i) => s.key === b[i].key && s.tone === b[i].tone && s.label === b[i].label);

/** One pill per subsystem, derived from the frame on screen. */
export function StatusPills() {
  const statuses = useConsoleSelect((s) => deriveStatus(s.frame), sameStatus);
  return (
    <section className="panel">
      <h2 className="engraved">Status</h2>
      <div className="cluster gap-2" role="group" aria-label="Status">
        {statuses.map((status) => (
          <Pill key={status.key} tone={status.tone}>
            {status.label}
          </Pill>
        ))}
      </div>
    </section>
  );
}
