import { useEffect } from "react";
import { Controls } from "@/components/Controls";
import { ModeLights } from "@/components/ModeLights";
import { Nameplate } from "@/components/Nameplate";
import { OrbitView } from "@/components/OrbitView";
import { PointingGraph } from "@/components/PointingGraph";
import { ReplayBar } from "@/components/ReplayBar";
import { StatusPills } from "@/components/StatusPills";
import { WheelGraph } from "@/components/WheelGraph";
import { Toaster } from "@/components/ui/sonner";
import { playback, shallowEqual, useConsoleSelect } from "@/lib/playback";
import { simStore } from "@/lib/sim-store";
import { useTheme } from "@/lib/theme";

// The whole page is one faceplate: a nameplate strip, the orbit view with the
// controls under it, and a slim instrument column on the right.
//
// The shell only follows what rarely changes (connection, config, live or
// replay). Each instrument selects its own readouts from the playback store
// (playback.ts: blended live, or the replay playhead), so a new frame
// re-renders only the readouts whose text changed, not the whole console.
export default function App() {
  const { connection, config, online, mode, replayPlaying } = useConsoleSelect(
    (s) => ({ connection: s.connection, config: s.config, online: s.connection === "online" && s.live !== null, mode: s.mode, replayPlaying: s.replayPlaying }),
    shallowEqual,
  );
  const [theme, setTheme] = useTheme();

  useEffect(() => {
    const stopStream = simStore.start();
    const stopPlayback = playback.start();
    return () => {
      stopPlayback();
      stopStream();
    };
  }, []);

  const replay = mode === "replay";

  return (
    <>
      <div className="wrap">
        <Nameplate connection={connection} replay={replay} theme={theme} onThemeChange={setTheme} />
        <hr className="groove" />
        <div className="console">
          <main className="stack">
            <section className="panel" aria-label="Orbit view">
              <OrbitView connection={connection} config={config} />
              <ReplayBar online={online} mode={mode} />
              <Controls online={online} config={config} replay={replay} replayPlaying={replayPlaying} />
            </section>
          </main>
          <aside className="stack" aria-label="Instruments">
            <ModeLights config={config} />
            <PointingGraph />
            <WheelGraph config={config} />
            <StatusPills />
          </aside>
        </div>
      </div>
      <Toaster theme={theme} />
    </>
  );
}
