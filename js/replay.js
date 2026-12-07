/**
 * Recompute a track from an exported session JSON, or from a saved session
 * object. Use this to replay a recording offline:
 *
 *   node --input-type=module -e '
 *   import { readFileSync } from "node:fs";
 *   import { replaySession } from "./js/replay.js";
 *   const session = JSON.parse(readFileSync("session.json", "utf8"));
 *   const track = replaySession(session);
 *   console.log({
 *     mode: track.mode,
 *     stillFraction: track.stillFraction,
 *     zuptEnabled: track.zuptEnabled,
 *     distance: track.summary.distanceGround,
 *     displacement: track.summary.displacementGround,
 *     accelBias: track.accelBias,
 *     caveats: track.caveats,
 *   });
 *   '
 *
 * Overrides win over the settings stored in the file. For an export that
 * has no settings, pass `{ sensorMode: "motion" }` to match an IMU-only run.
 */

import { computeTrack } from "./fusion.js";

function columnarToSamples(motion) {
  if (!motion) return [];
  if (Array.isArray(motion)) return motion;
  if (!Array.isArray(motion.t)) return [];
  const n = motion.t.length;
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    out[i] = {
      t: motion.t[i],
      ax: motion.ax?.[i],
      ay: motion.ay?.[i],
      az: motion.az?.[i],
      agx: motion.agx?.[i],
      agy: motion.agy?.[i],
      agz: motion.agz?.[i],
      ra: motion.ra?.[i],
      rb: motion.rb?.[i],
      rg: motion.rg?.[i],
      alpha: motion.alpha?.[i],
      beta: motion.beta?.[i],
      gamma: motion.gamma?.[i],
    };
  }
  return out;
}

/**
 * @param {object} session exported JSON or a packed recording
 * @param {object} [overrides] sensorMode, zupt, calibrate, calibrationSeconds
 */
export function replaySession(session, overrides = {}) {
  const src = session || {};
  const settings = src.settings || {};
  const sensorMode = overrides.sensorMode || settings.sensorMode || "fused";
  const zupt = overrides.zupt !== undefined ? overrides.zupt : settings.zupt;
  const calibrate = overrides.calibrate !== undefined ? overrides.calibrate : settings.calibrate;
  const options = { sensorMode, zupt };
  if (overrides.calibrationSeconds != null) {
    options.calibrationSeconds = overrides.calibrationSeconds;
  } else if (calibrate === false) {
    options.calibrationSkipped = true;
  }
  return computeTrack(columnarToSamples(src.motion), src.gps || [], options);
}
