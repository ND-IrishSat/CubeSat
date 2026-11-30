import { useEffect } from "react";
import { Controls } from "@/components/Controls";
import { ModeLights } from "@/components/ModeLights";
import { Nameplate } from "@/components/Nameplate";
import { OrbitView } from "@/components/OrbitView";
import { PointingDial } from "@/components/PointingDial";
import { ReplayBar } from "@/components/ReplayBar";
import { StatusPills } from "@/components/StatusPills";
import { WheelGauges } from "@/components/WheelGauges";
import { Toaster } from "@/components/ui/sonner";
import { playback, useConsole } from "@/lib/playback";
import { simStore } from "@/lib/sim-store";
import { useTheme } from "@/lib/theme";

// The whole page is one faceplate: a nameplate strip, the orbit view with the
// controls under it, and a slim instrument column on the right.
//
// `frame` is what the console shows (playback.ts: blended live, or the replay
// playhead); `live` is the newest frame as received, for server state such as
// running, scenario and speed.
export default function App() {
  const { connection, config, live, frame, mode, replayPlaying, history, behind } = useConsole();
  const [theme, setTheme] = useTheme();

  useEffect(() => {
    const stopStream = simStore.start();
    const stopPlayback = playback.start();
    return () => {
      stopPlayback();
      stopStream();
    };
  }, []);

  const online = connection === "online" && live !== null;
  const replay = mode === "replay";

  return (
    <>
      <div className="wrap">
        <Nameplate connection={connection} live={live} frame={frame} replay={replay} theme={theme} onThemeChange={setTheme} />
        <hr className="groove" />
        <div className="console">
          <main className="stack">
            <section className="panel" aria-label="Orbit view">
              <OrbitView connection={connection} config={config} frame={frame} />
              <ReplayBar online={online} live={live} frame={frame} mode={mode} history={history} behind={behind} />
              <Controls online={online} config={config} frame={live} replay={replay} replayPlaying={replayPlaying} />
            </section>
          </main>
          <aside className="stack" aria-label="Instruments">
            <ModeLights config={config} frame={frame} />
            <PointingDial frame={frame} />
            <WheelGauges config={config} frame={frame} />
            <StatusPills frame={frame} />
          </aside>
        </div>
      </div>
      <Toaster theme={theme} />
    </>
  );
}
