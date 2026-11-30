// Key to what is drawn around the spacecraft in the orbit view. Colors are the
// same CSS tokens the scene reads (--beam-*, --axis-*), so the key follows a
// token change. Collapsible, open by default.

type Swatch =
  | { kind: "cone"; color: string }
  | { kind: "ray"; color: string; dashed?: boolean; width?: number }
  | { kind: "arrow"; color: string };

interface Item {
  label: string;
  swatch: Swatch;
}

const ITEMS: Item[] = [
  { label: "Comm patch beam", swatch: { kind: "cone", color: "var(--beam-comm)" } },
  { label: "GPS patch cone", swatch: { kind: "cone", color: "var(--beam-gps)" } },
  { label: "Zenith", swatch: { kind: "ray", color: "var(--beam-zenith)" } },
  { label: "Sun (gray, dashed in eclipse)", swatch: { kind: "ray", color: "var(--beam-sun)", width: 2.5 } },
  { label: "Solar panel normal", swatch: { kind: "arrow", color: "var(--beam-panel)" } },
  { label: "Station: downlink", swatch: { kind: "ray", color: "var(--beam-downlink)" } },
  { label: "Station: no downlink", swatch: { kind: "ray", color: "var(--beam-idle)", dashed: true } },
];

const AXES = [
  { label: "X", color: "var(--axis-x)" },
  { label: "Y", color: "var(--axis-y)" },
  { label: "Z", color: "var(--axis-z)" },
];

function SwatchIcon({ swatch }: { swatch: Swatch }) {
  return (
    <svg viewBox="0 0 28 12" width="28" height="12" aria-hidden="true">
      {swatch.kind === "cone" && <path d="M2 6 L26 1 L26 11 Z" fill={swatch.color} fillOpacity={0.35} stroke={swatch.color} strokeWidth={1.2} />}
      {swatch.kind === "ray" && (
        <line x1="2" y1="6" x2="26" y2="6" stroke={swatch.color} strokeWidth={swatch.width ?? 2} strokeLinecap="round" strokeDasharray={swatch.dashed ? "3 3" : undefined} />
      )}
      {swatch.kind === "arrow" && (
        <>
          <line x1="2" y1="6" x2="20" y2="6" stroke={swatch.color} strokeWidth={2.5} />
          <path d="M19 2 L26 6 L19 10 Z" fill={swatch.color} />
        </>
      )}
    </svg>
  );
}

export function ViewLegend() {
  return (
    <details className="legend" open>
      <summary>Key</summary>
      <ul>
        {ITEMS.map((item) => (
          <li key={item.label}>
            <SwatchIcon swatch={item.swatch} />
            <span>{item.label}</span>
          </li>
        ))}
        <li>
          <span className="legend-axes" aria-hidden="true">
            {AXES.map((a) => (
              <b key={a.label} style={{ color: a.color }}>
                {a.label}
              </b>
            ))}
          </span>
          <span>Body axes (X red, Y violet, Z gray)</span>
        </li>
      </ul>
    </details>
  );
}
