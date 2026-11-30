/** Shown over a 3D view while the simulator API cannot be reached. */
export function OfflineNotice({ compact = false }: { compact?: boolean }) {
  return (
    <div className="offline" role={compact ? undefined : "status"}>
      <div>
        <h3>Simulator offline</h3>
        {!compact && <p>Start it from the project folder. This page reconnects on its own.</p>}
        <code>python -m simulator</code>
      </div>
    </div>
  );
}
