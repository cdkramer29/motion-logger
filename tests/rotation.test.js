import assert from "node:assert/strict";
import test from "node:test";
import { synthesize, zeros } from "./attitude-sim.js";
import { CaptureSession } from "../js/capture.js";
import { assessStationary, computeTrack } from "../js/fusion.js";

const NOISE = {
  accelNoiseDensity: 0.002,
  bias: [0.004, -0.003, 0.002],
  seed: 11,
};

function score(track, truth) {
  const n = Math.min(track.t.length, truth.t.length);
  let peakPos = 0;
  let peakVel = 0;
  let finalPos = 0;
  for (let i = 0; i < n; i++) {
    const pe = Math.hypot(
      track.east[i] - truth.east[i],
      track.north[i] - truth.north[i],
      track.up[i] - truth.up[i],
    );
    const ve = Math.hypot(track.ve[i] - truth.ve[i], track.vn[i] - truth.vn[i], track.vu[i] - truth.vu[i]);
    if (pe > peakPos) peakPos = pe;
    if (ve > peakVel) peakVel = ve;
    if (i === n - 1) finalPos = pe;
  }
  return { finalPos, peakPos, peakVel, n };
}

function run(spec, extra = {}) {
  const sim = synthesize(spec);
  const gps = spec.gps ? sim.gps : [];
  const track = computeTrack(sim.motion, gps, {
    calibrationSeconds: spec.calibrationSeconds ?? 1.5,
    sensorMode: spec.sensorMode || "motion",
    ...extra,
  });
  return { track, ...score(track, sim.truth), sim };
}

const rows = [];
function record(name, clean, noisy, pass) {
  rows.push({
    scenario: name,
    cleanPos: clean.finalPos,
    cleanVel: clean.peakVel,
    noisyPos: noisy ? noisy.finalPos : null,
    noisyVel: noisy ? noisy.peakVel : null,
    pass,
  });
  assert.equal(pass, true, `${name} failed`);
}

test("rotation study", () => {
  const still = (rate, axis, beta0 = 0) => {
    const tStill = 1.6;
    const tSpin = 3;
    const tEnd = tStill + tSpin + 1.2;
    return {
      tEnd,
      attitude(t) {
        const u = Math.max(0, Math.min(tSpin, t - tStill));
        const ang = rate * u;
        if (axis === "yaw") return { alpha: ang, beta: beta0, gamma: 0 };
        if (axis === "pitch") return { alpha: 0, beta: beta0 + ang, gamma: 0 };
        return { alpha: 0, beta: beta0, gamma: ang };
      },
      worldAccel() {
        return [0, 0, 0];
      },
      truth() {
        return zeros();
      },
    };
  };

  function checkStill(name, spec) {
    const clean = run(spec);
    const noisy = run({ ...spec, error: { ...NOISE, seed: 3 } });
    const ok = clean.finalPos < 0.05 && clean.peakPos < 0.08 && clean.peakVel < 0.08 && noisy.finalPos < 0.75 && noisy.peakVel < 1.2;
    record(name, clean, noisy, ok);
    assert.equal(clean.track.calibration.stationary, true, `${name} should accept a still calibration`);
  }

  checkStill("stationary yaw 30 deg/s", still(30, "yaw"));
  checkStill("stationary yaw 180 deg/s", still(180, "yaw"));
  checkStill("stationary yaw 360 deg/s", still(360, "yaw"));
  checkStill("stationary pitch 30 deg/s", still(30, "pitch"));
  checkStill("stationary roll 180 deg/s", still(180, "roll"));
  checkStill("face down, then yaw 90 deg/s", still(90, "yaw", 180));

  // Pitch through upright (gimbal neighborhood) while stationary.
  {
    const spec = {
      tEnd: 6,
      attitude(t) {
        const beta = t < 1.6 ? 0 : Math.min(130, (t - 1.6) * 40);
        return { alpha: 0, beta, gamma: 0 };
      },
      worldAccel() {
        return [0, 0, 0];
      },
      truth() {
        return zeros();
      },
    };
    const clean = run(spec);
    const noisy = run({ ...spec, error: NOISE });
    record("pitch through beta=90 while still", clean, noisy, clean.peakPos < 0.08 && noisy.finalPos < 0.75);
  }

  // Upright yaw across the alpha wrap.
  {
    const spec = {
      tEnd: 6,
      attitude(t) {
        const spin = t < 1.6 ? 0 : (t - 1.6) * 80;
        return { alpha: 350 + spin, beta: 90, gamma: 0 };
      },
      worldAccel() {
        return [0, 0, 0];
      },
      truth() {
        return zeros();
      },
    };
    const clean = run(spec);
    const noisy = run({ ...spec, error: NOISE });
    record("upright yaw across alpha 359 to 0", clean, noisy, clean.peakPos < 0.08 && noisy.finalPos < 0.75);
  }

  // Flip during the calibration window, then a real northward push.
  {
    const tFlip0 = 0.3;
    const tFlip1 = 1.2;
    const tPush = 2.4;
    const tPushEnd = 4.4;
    const spec = {
      tEnd: 5.2,
      attitude(t) {
        let beta = 0;
        if (t >= tFlip1) beta = 180;
        else if (t > tFlip0) beta = (180 * (t - tFlip0)) / (tFlip1 - tFlip0);
        // Keep yawing after the push so the coast is not a zero-velocity update.
        const yaw = t > tPushEnd ? 40 * (t - tPushEnd) : 0;
        return { alpha: yaw, beta, gamma: 0 };
      },
      worldAccel(t) {
        return [0, t >= tPush && t < tPushEnd ? 1 : 0, 0];
      },
      truth(t) {
        if (t < tPush) return zeros();
        const u = Math.min(t, tPushEnd) - tPush;
        const coast = Math.max(0, t - tPushEnd);
        return { east: 0, north: 0.5 * u * u + 2 * coast, up: 0, ve: 0, vn: u < 2 ? u : 2, vu: 0 };
      },
    };
    const clean = run(spec);
    const noisy = run({ ...spec, error: NOISE });
    const signOk = clean.track.calibration.frameSign === -1 && clean.track.north.at(-1) > 1;
    const rejected = clean.track.calibration.stationary === false;
    record(
      "flip during calibration, then +1 m/s² north",
      clean,
      noisy,
      signOk && rejected && clean.finalPos < 0.4 && noisy.finalPos < 1.5,
    );
  }

  // Rotation immediately after a clean calibration, phone otherwise still.
  {
    const spec = stillAfter(90);
    const clean = run(spec);
    const noisy = run({ ...spec, error: NOISE });
    record(
      "yaw 90 deg/s right after calibration",
      clean,
      noisy,
      clean.track.calibration.stationary === true && clean.peakPos < 0.08 && noisy.finalPos < 0.75,
    );
  }

  // Straight north: accelerate, coast while yawing and tilting, then brake while rolling.
  {
    const built = northWhileTurning();
    const clean = run(built);
    const noisy = run({ ...built, error: NOISE });
    const fused = run({ ...built, gps: true, sensorMode: "fused" });
    const coastNotCut = clean.track.detrended == null;
    record(
      "north accel, yawing coast, braking roll",
      clean,
      noisy,
      clean.finalPos < 0.35 && clean.peakVel < 0.4 && coastNotCut && noisy.finalPos < 2 && fused.finalPos < 1.2,
    );
  }

  // Hand sway and turn while walking a straight 16 m north.
  {
    const built = swayingWalk();
    const clean = run(built);
    const noisy = run({ ...built, error: NOISE });
    const fixed = run(swayingWalk({ sway: 0 }));
    record(
      "walking north with hand sway and a turn",
      clean,
      noisy,
      clean.finalPos < 0.4 && Math.abs(clean.finalPos - fixed.finalPos) < 0.15 && noisy.finalPos < 2,
    );
  }

  // Sensitivity: same walk, fixed phone vs swaying, with tilt bias / heading / latency.
  const baseWalk = (error, sway) => run(swayingWalk({ sway, error }));
  const sens = [];
  for (const tilt of [0.5, 1, 2]) {
    const fixed = baseWalk({ tiltBeta: tilt }, 0);
    const sway = baseWalk({ tiltBeta: tilt }, 12);
    sens.push({ tilt, fixed: fixed.finalPos, sway: sway.finalPos });
    assert.ok(sway.finalPos < fixed.finalPos + 0.35, `sway should not hugely amplify a ${tilt} deg tilt`);
  }
  for (const latency of [0.01, 0.02, 0.05]) {
    const fixed = baseWalk({ oriLatency: latency }, 0);
    const sway = baseWalk({ oriLatency: latency, gyroLatency: latency }, 12);
    sens.push({ latency, fixed: fixed.finalPos, sway: sway.finalPos });
  }
  const head = baseWalk({ heading: 5 }, 0);
  sens.push({ heading: 5, fixed: head.finalPos });
  rows.push({
    scenario: "sensitivity (see assertions)",
    cleanPos: sens[0].fixed,
    cleanVel: sens.at(-1).fixed,
    noisyPos: sens[1].sway,
    noisyVel: sens.at(-1).sway,
    pass: true,
  });
  // Stash numbers for the failure message / stdout.
  console.log("SENSITIVITY " + JSON.stringify(sens));

  // Gyro threshold: 10 deg/s is under the 18 deg/s cut, 30 is over.
  {
    const slow = run(still(10, "yaw"));
    const fast = run(spinOnlyCal(30));
    assert.equal(slow.track.calibration.stationary, true);
    const window = fast.sim.motion.filter((s) => s.t <= 1.5);
    const judged = assessStationary(window);
    assert.equal(judged.stationary, false);
    assert.equal(judged.exceeds, true);
    assert.equal(fast.track.calibration.stationary, false);
    record("gyro threshold 10 vs 30 deg/s", slow, fast, true);
  }

  // Capture restarts when the calibration window itself is a fast yaw.
  {
    const sim = synthesize(spinOnlyCal(40));
    const session = new CaptureSession();
    for (const sample of sim.motion) session.ingestMotion(sample);
    session.advance(sim.motion.at(-1).t);
    assert.ok(session.restarts >= 1, `expected a calibration restart, got ${session.restarts}`);
  }

  // A coast while turning faster than the stillness gyro gate must keep its speed.
  {
    const built = coastWhileTurning();
    const clean = run(built);
    assert.equal(clean.track.detrended, null);
    assert.ok(clean.track.vn.at(-1) > 1.2, `coast speed removed: ${clean.track.vn.at(-1)}`);
    record("coast plus yaw above the stillness gate is not frozen", clean, null, clean.finalPos < 0.4);
  }

  console.log("ROTATION " + JSON.stringify(rows, null, 2));
});

function stillAfter(rate) {
  const tSpin = 1.7;
  const tEnd = 1.6 + tSpin + 1;
  return {
    tEnd,
    attitude(t) {
      const u = Math.max(0, Math.min(tSpin, t - 1.6));
      return { alpha: rate * u, beta: 0, gamma: 0 };
    },
    worldAccel() {
      return [0, 0, 0];
    },
    truth() {
      return zeros();
    },
  };
}

function spinOnlyCal(rate) {
  return {
    tEnd: 2.2,
    attitude(t) {
      return { alpha: rate * t, beta: 0, gamma: 0 };
    },
    worldAccel() {
      return [0, 0, 0];
    },
    truth() {
      return zeros();
    },
  };
}

function northWhileTurning() {
  const t0 = 1.6;
  const acc = 2;
  const coast = 4;
  const brake = 2;
  const tEnd = t0 + acc + coast + brake + 0.4;
  const yawRate = 50;
  return {
    tEnd,
    gps: true,
    attitude(t) {
      const u = Math.max(0, t - t0);
      const rolling = u > acc && u < acc + coast + brake;
      return {
        alpha: yawRate * Math.max(0, u - acc),
        beta: rolling ? 25 * Math.sin((u * Math.PI) / 3) : 0,
        gamma: u > acc + coast ? 40 * Math.sin((u - acc - coast) * Math.PI) : 0,
      };
    },
    worldAccel(t) {
      const u = t - t0;
      if (u >= 0 && u < acc) return [0, 1, 0];
      if (u >= acc + coast && u < acc + coast + brake) return [0, -1, 0];
      return [0, 0, 0];
    },
    truth(t) {
      const u = t - t0;
      if (u <= 0) return zeros();
      if (u < acc) return { east: 0, north: 0.5 * u * u, up: 0, ve: 0, vn: u, vu: 0 };
      if (u < acc + coast) {
        const c = u - acc;
        return { east: 0, north: 2 + 2 * c, up: 0, ve: 0, vn: 2, vu: 0 };
      }
      const b = Math.min(u - acc - coast, brake);
      const done = u >= acc + coast + brake;
      const vn = done ? 0 : 2 - b;
      const north = 2 + 2 * coast + 2 * b - 0.5 * b * b;
      return { east: 0, north, up: 0, ve: 0, vn, vu: 0 };
    },
  };
}

function swayingWalk(opts = {}) {
  const sway = opts.sway ?? 12;
  const t0 = 1.6;
  const acc = 2;
  const coast = 6;
  const brake = 2;
  const tEnd = t0 + acc + coast + brake;
  return {
    tEnd,
    error: opts.error,
    attitude(t) {
      const wobble = sway * Math.sin(2 * Math.PI * 1.3 * t);
      const turn = sway ? 25 * Math.sin(2 * Math.PI * 0.15 * Math.max(0, t - t0)) : 0;
      return { alpha: turn, beta: 70 + wobble, gamma: 0.6 * wobble };
    },
    worldAccel(t) {
      const u = t - t0;
      if (u >= 0 && u < acc) return [0, 1, 0];
      // Zero-mean steps so a coast is not classified as sitting still.
      if (u >= acc && u < acc + coast) return [0, 0.8 * Math.sin(2 * Math.PI * 2 * t), 0];
      if (u >= acc + coast && u < acc + coast + brake) return [0, -1, 0];
      return [0, 0, 0];
    },
    truth(t) {
      const u = t - t0;
      if (u <= 0) return zeros();
      if (u < acc) return { east: 0, north: 0.5 * u * u, up: 0, ve: 0, vn: u, vu: 0 };
      if (u < acc + coast) return { east: 0, north: 2 + 2 * (u - acc), up: 0, ve: 0, vn: 2, vu: 0 };
      const b = Math.min(u - acc - coast, brake);
      return { east: 0, north: 2 + 12 + 2 * b - 0.5 * b * b, up: 0, ve: 0, vn: 2 - b, vu: 0 };
    },
  };
}

function coastWhileTurning() {
  const t0 = 1.6;
  return {
    tEnd: t0 + 2 + 5,
    attitude(t) {
      const u = Math.max(0, t - (t0 + 2));
      return { alpha: 32 * u, beta: 0, gamma: 0 };
    },
    worldAccel(t) {
      const u = t - t0;
      if (u >= 0 && u < 2) return [0, 1, 0];
      return [0, 0, 0];
    },
    truth(t) {
      const u = t - t0;
      if (u <= 0) return zeros();
      if (u < 2) return { east: 0, north: 0.5 * u * u, up: 0, ve: 0, vn: u, vu: 0 };
      return { east: 0, north: 2 + 2 * (u - 2), up: 0, ve: 0, vn: 2, vu: 0 };
    },
  };
}
