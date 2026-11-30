import { useEffect, useRef, useState } from "react";
import type { SimConfig } from "@/lib/api";
import { playback } from "@/lib/playback";
import type { Connection } from "@/lib/sim-store";
import { onThemeChange, prefersReducedMotion } from "@/lib/theme";
import { AttitudeIcon } from "./AttitudeIcon";
import { FlightReadouts } from "./FlightReadouts";
import { OfflineNotice } from "./OfflineNotice";
import { Segmented } from "./ui/segmented";
import { ViewLegend } from "./ViewLegend";
import { OrbitScene, type CameraMode } from "./orbit/scene";

const CAMERAS = [
  { value: "earth", label: "Earth" },
  { value: "follow", label: "Follow" },
] as const;

interface OrbitViewProps {
  connection: Connection;
  config: SimConfig | null;
}

/**
 * The one 3D view: Earth, orbit, station, and the spacecraft with what it
 * points at, the desired-attitude inset, and the Earth / Follow camera selector.
 */
export function OrbitView({ connection, config }: OrbitViewProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const sunCueRef = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<OrbitScene | null>(null);
  const [failed, setFailed] = useState(false);
  const [camera, setCamera] = useState<CameraMode>("earth");

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    let scene: OrbitScene;
    try {
      scene = new OrbitScene({ canvas, getFrame: (now) => playback.frameAt(now), onTick: (tick) => playback.onTick(tick), getEpoch: () => playback.epoch, reducedMotion: prefersReducedMotion, sunCue: sunCueRef.current });
    } catch {
      setFailed(true); // no WebGL
      return;
    }
    sceneRef.current = scene;
    scene.start();
    const stopWatching = onThemeChange(() => scene.refreshColors());
    return () => {
      stopWatching();
      scene.dispose();
      sceneRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (config) sceneRef.current?.setConfig(config);
  }, [config]);

  useEffect(() => {
    sceneRef.current?.setCameraMode(camera);
  }, [camera]);

  return (
    <div className="screen">
      <canvas
        ref={canvasRef}
        aria-label={
          camera === "follow"
            ? "3D view following the CubeSat along its orbit. Drag to look around it, scroll or pinch to zoom."
            : "3D view of the CubeSat in orbit. Drag to rotate, scroll or pinch to zoom."
        }
        hidden={failed}
      />
      {/* Where the sun is: a label under the disc, or an icon and arrow on the border when it is out of view. Placed by the scene each frame. */}
      <div ref={sunCueRef} className="sun-cue" data-state="hidden" aria-hidden="true" hidden={failed}>
        <span className="sun-cue-arrow" data-part="arrow">
          <svg viewBox="0 0 16 16" aria-hidden="true">
            <path d="M3 3l10 5-10 5 3-5z" fill="currentColor" />
          </svg>
        </span>
        <span className="sun-cue-icon">
          <svg viewBox="0 0 24 24" aria-hidden="true">
            <circle cx="12" cy="12" r="4.6" fill="currentColor" />
            <g stroke="currentColor" strokeWidth="2" strokeLinecap="round">
              <path d="M12 2.5v2.6M12 18.9v2.6M2.5 12h2.6M18.9 12h2.6M5.3 5.3l1.8 1.8M16.9 16.9l1.8 1.8M5.3 18.7l1.8-1.8M16.9 7.1l1.8-1.8" />
            </g>
          </svg>
        </span>
        <span className="sun-cue-label" data-part="label">Sun</span>
      </div>
      {failed ? (
        <div className="offline">
          <div>
            <h3>3D view unavailable</h3>
            <p>This browser could not start WebGL. The instruments still work.</p>
          </div>
        </div>
      ) : (
        <>
          <AttitudeIcon config={config} />
          <ViewLegend />
          <div className="view-switch">
            <Segmented aria-label="Camera" value={camera} options={CAMERAS} onValueChange={setCamera} />
            <FlightReadouts />
          </div>
        </>
      )}
      {connection === "offline" && !failed && <OfflineNotice />}
    </div>
  );
}
