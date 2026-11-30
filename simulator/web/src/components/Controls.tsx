import { faForwardStep, faPause, faPlay, faRotateRight } from "@fortawesome/free-solid-svg-icons";
import { FontAwesomeIcon } from "@fortawesome/react-fontawesome";
import { Button } from "@/components/ui/button";
import { Segmented, type SegmentedOption } from "@/components/ui/segmented";
import type { Command, ScenarioInfo, SimConfig } from "@/lib/api";
import { send } from "@/lib/commands";
import { speedLabel } from "@/lib/format";
import { playback, useConsoleSelect } from "@/lib/playback";
import { useReconciled } from "@/lib/use-reconciled";

interface ControlsProps {
  online: boolean;
  config: SimConfig | null;
  /** The console is showing the replay buffer. */
  replay: boolean;
  /** The replay is playing forward. */
  replayPlaying: boolean;
}

/** Layout placeholders while the config has not arrived; the controls are disabled then. */
const PLACEHOLDER_SCENARIOS: ScenarioInfo[] = [
  { name: "normal", label: "Normal", start: "BOOT", detail: "Boot → detumble → orient → operational" },
  { name: "detumble", label: "Detumble", start: "DETUMBLE", detail: "From launch until stable" },
  { name: "operational", label: "Operational", start: "OPERATIONAL", detail: "Cycles the pointing modes" },
];
const PLACEHOLDER_SPEEDS = [10, 50, 100];

/**
 * Leave replay for a restart: the run starts over, so the old buffer no
 * longer applies. If scrubbing paused a running simulator, it runs again.
 */
async function restartFromReplay(command: Command): Promise<void> {
  const wasRunning = playback.exitReplay();
  const ok = await send(command);
  if (ok && wasRunning) await send({ cmd: "play" });
}

/** Run/pause (in replay: play/pause the replay, plus Live), the scenario selector, Restart, and the speed selector, in one row under the view. */
export function Controls({ online, config, replay, replayPlaying }: ControlsProps) {
  // Server state from the newest frame as received, not the replayed one.
  const [running, setRunning] = useReconciled(useConsoleSelect((s) => s.live?.running));
  const [scenario, setScenario] = useReconciled(useConsoleSelect((s) => s.live?.scenario));
  const [speed, setSpeed] = useReconciled(useConsoleSelect((s) => s.live?.speed));

  const scenarios = config?.scenarios ?? PLACEHOLDER_SCENARIOS;
  const speeds: SegmentedOption<string>[] = (config?.speeds ?? PLACEHOLDER_SPEEDS).map((s) => ({ value: String(s), label: speedLabel(s) }));

  const restart = (command: Command) => {
    if (replay) void restartFromReplay(command);
    else void send(command);
  };

  return (
    <div className="controls">
      {replay ? (
        <div className="replay-keys">
          <Button
            variant="primary"
            size="round"
            disabled={!online}
            aria-label={replayPlaying ? "Pause the replay" : "Play the replay from here"}
            title={replayPlaying ? "Pause the replay" : "Play from here (goes live when it catches up)"}
            onClick={() => (replayPlaying ? playback.pauseReplay() : playback.playReplay())}
          >
            <FontAwesomeIcon icon={replayPlaying ? faPause : faPlay} />
          </Button>
          <Button
            variant="live"
            size="round"
            disabled={!online}
            aria-label="Back to live: leave the replay and run"
            title="Back to live"
            onClick={() => {
              setRunning(true);
              playback.goLive();
            }}
          >
            <FontAwesomeIcon icon={faForwardStep} aria-hidden />
            <span className="key-caption">Live</span>
          </Button>
        </div>
      ) : (
        <Button
          variant="primary"
          size="round"
          disabled={!online}
          aria-label={running ? "Pause" : "Run"}
          onClick={() => {
            setRunning(!running);
            void send({ cmd: running ? "pause" : "play" });
          }}
        >
          <FontAwesomeIcon icon={running ? faPause : faPlay} />
        </Button>
      )}
      <div className="control control-scenarios">
        <span className="control-label">Scenario</span>
        <Segmented
          aria-label="Scenario"
          accent
          disabled={!online}
          value={scenario ?? null}
          options={scenarios.map((s) => ({ value: s.name, label: s.label }))}
          onValueChange={(next) => {
            setScenario(next);
            restart({ cmd: "scenario", value: next });
          }}
        />
        <span className="scenario-detail">{scenarios.find((s) => s.name === scenario)?.detail ?? ""}</span>
      </div>
      <Button
        variant="secondary"
        className="key-restart"
        disabled={!online}
        aria-label="Restart this scenario from the beginning"
        onClick={() => restart({ cmd: "reset" })}
      >
        <FontAwesomeIcon icon={faRotateRight} aria-hidden />
        Restart
      </Button>
      <div className="control">
        <span className="control-label">Speed</span>
        <Segmented
          aria-label="Speed"
          accent
          disabled={!online}
          value={speed === undefined ? null : String(speed)}
          options={speeds}
          onValueChange={(next) => {
            setSpeed(Number(next));
            void send({ cmd: "speed", value: Number(next) });
          }}
        />
      </div>
    </div>
  );
}
