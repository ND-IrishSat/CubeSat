import monogram from "@/assets/nd-monogram.svg";
import { ThemeToggle } from "@/components/ThemeToggle";
import { Lcd } from "@/components/ui/lcd";
import { Led, type LedColor } from "@/components/ui/led";
import { Pill } from "@/components/ui/pill";
import type { SimFrame } from "@/lib/api";
import { missionClock, utcClock } from "@/lib/format";
import type { Connection } from "@/lib/sim-store";
import type { Tone } from "@/lib/status";
import type { Theme } from "@/lib/theme";

interface NameplateProps {
  connection: Connection;
  /** Newest frame as received: the run state. */
  live: SimFrame | null;
  /** The frame on screen (live or replay): the clocks. */
  frame: SimFrame | null;
  replay: boolean;
  theme: Theme;
  onThemeChange: (theme: Theme) => void;
}

function runState(connection: Connection, frame: SimFrame | null, replay: boolean): { tone: Tone; led: LedColor; label: string } {
  if (connection === "offline") return { tone: "danger", led: "red", label: "Offline" };
  if (!frame) return { tone: "idle", led: "off", label: "Connecting" };
  if (replay) return { tone: "gold", led: "gold", label: "Replay" };
  return frame.running ? { tone: "ok", led: "green", label: "Running" } : { tone: "idle", led: "off", label: "Paused" };
}

export function Nameplate({ connection, live, frame, replay, theme, onThemeChange }: NameplateProps) {
  const state = runState(connection, live, replay);
  return (
    <header className="plate">
      <div className="mark well">
        <img src={monogram} alt="Notre Dame monogram" />
      </div>
      <div className="name">
        <b>SHAMROCK</b>
        <span>CubeSat simulator · IrishSat</span>
      </div>
      <Lcd size="plate" label="Mission elapsed">{missionClock(frame?.t_rel)}</Lcd>
      {frame?.utc != null && (
        <Lcd size="plate" label="Sim UTC" className="lcd-utc">{utcClock(frame.utc)}</Lcd>
      )}
      <Pill tone={state.tone}>
        <Led color={state.led} />
        <span role="status">{state.label}</span>
      </Pill>
      <ThemeToggle theme={theme} onChange={onThemeChange} />
    </header>
  );
}
