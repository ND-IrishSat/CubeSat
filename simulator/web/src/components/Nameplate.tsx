import monogram from "@/assets/nd-monogram.svg";
import { ThemeToggle } from "@/components/ThemeToggle";
import { Lcd } from "@/components/ui/lcd";
import { Led, type LedColor } from "@/components/ui/led";
import { Pill } from "@/components/ui/pill";
import { missionClock, utcClock } from "@/lib/format";
import { shallowEqual, useConsoleSelect } from "@/lib/playback";
import type { Connection } from "@/lib/sim-store";
import type { Tone } from "@/lib/status";
import type { Theme } from "@/lib/theme";

interface NameplateProps {
  connection: Connection;
  replay: boolean;
  theme: Theme;
  onThemeChange: (theme: Theme) => void;
}

function runState(connection: Connection, live: { running: boolean } | null, replay: boolean): { tone: Tone; led: LedColor; label: string } {
  if (connection === "offline") return { tone: "danger", led: "red", label: "Offline" };
  if (!live) return { tone: "idle", led: "off", label: "Connecting" };
  if (replay) return { tone: "gold", led: "gold", label: "Replay" };
  return live.running ? { tone: "ok", led: "green", label: "Running" } : { tone: "idle", led: "off", label: "Paused" };
}

export function Nameplate({ connection, replay, theme, onThemeChange }: NameplateProps) {
  // The newest frame as received gives the run state; the frame on screen (live or replay) the clocks.
  const { hasLive, running, clock, utc } = useConsoleSelect(
    (s) => ({
      hasLive: s.live !== null,
      running: s.live?.running === true,
      clock: missionClock(s.frame?.t_rel),
      utc: s.frame?.utc != null ? utcClock(s.frame.utc) : null,
    }),
    shallowEqual,
  );
  const state = runState(connection, hasLive ? { running } : null, replay);
  return (
    <header className="plate">
      <div className="mark well">
        <img src={monogram} alt="Notre Dame monogram" />
      </div>
      <div className="name">
        <b>SHAMROCK</b>
        <span>CubeSat simulator · IrishSat</span>
      </div>
      <Lcd size="plate" label="Mission elapsed">{clock}</Lcd>
      {utc !== null && (
        <Lcd size="plate" label="Sim UTC" className="lcd-utc">{utc}</Lcd>
      )}
      <Pill tone={state.tone}>
        <Led color={state.led} />
        <span role="status">{state.label}</span>
      </Pill>
      <ThemeToggle theme={theme} onChange={onThemeChange} />
    </header>
  );
}
