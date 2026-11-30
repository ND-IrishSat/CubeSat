import { DASH, withUnit } from "@/lib/format";
import { shallowEqual, useConsoleSelect } from "@/lib/playback";

const COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];

/** Heading as whole degrees and the nearest of eight compass points, e.g. "144° SE". */
function headingText(deg: number | undefined): string {
  if (deg === undefined || !Number.isFinite(deg)) return DASH;
  const whole = Math.round(((deg % 360) + 360) % 360) % 360;
  return `${whole}° ${COMPASS[Math.round(whole / 45) % 8]}`;
}

const LVLH_HELP =
  "Attitude relative to the local orbit frame (LVLH, local vertical / local horizontal): " +
  "x points along the direction of travel, z points straight down at the Earth, and y completes the set (opposite the orbit normal). " +
  "Roll, pitch and yaw (3-2-1 Euler angles) are how far the spacecraft is turned from that frame; 0 / 0 / 0 means its body axes line up with it.";

/**
 * Overlay in the top-right corner of the orbit view, under the camera switch:
 * attitude in the local orbit frame (roll, pitch, yaw), ground-track heading,
 * and orbital and ground speed, for the frame on screen (live or replay).
 * Collapsible like the key; open by default.
 */
export function FlightReadouts() {
  const v = useConsoleSelect(({ frame }) => {
    const a = frame?.attitude_lvlh_deg;
    return {
      roll: withUnit(a?.roll, 1, "°"),
      pitch: withUnit(a?.pitch, 1, "°"),
      yaw: withUnit(a?.yaw, 1, "°"),
      heading: headingText(frame?.heading_deg),
      speed: withUnit(frame?.speed_km_s, 2, ""),
      ground: withUnit(frame?.ground_speed_km_s, 2, ""),
    };
  }, shallowEqual);
  const spoken = `Roll ${v.roll}, pitch ${v.pitch}, yaw ${v.yaw} from the local orbit frame`;

  return (
    <details className="flight" open>
      <summary>Flight</summary>
      <div className="flight-attitude" title={LVLH_HELP} role="group" aria-label={`Attitude, LVLH. ${spoken}. ${LVLH_HELP}`}>
        <span className="flight-caption">Attitude · LVLH</span>
        <dl className="flight-grid flight-grid-3 num" aria-hidden="true">
          <div><dt>Roll</dt><dd>{v.roll}</dd></div>
          <div><dt>Pitch</dt><dd>{v.pitch}</dd></div>
          <div><dt>Yaw</dt><dd>{v.yaw}</dd></div>
        </dl>
      </div>
      <dl className="flight-grid flight-grid-3 num">
        <div title="Ground-track heading, clockwise from north"><dt>Heading</dt><dd>{v.heading}</dd></div>
        <div title="Orbital speed (inertial), km/s"><dt>Speed</dt><dd>{v.speed}{v.speed !== DASH && <small> km/s</small>}</dd></div>
        <div title="Speed over the ground, km/s"><dt>Ground</dt><dd>{v.ground}{v.ground !== DASH && <small> km/s</small>}</dd></div>
      </dl>
    </details>
  );
}
