import assert from "node:assert/strict";
import test from "node:test";
import { CaptureSession } from "../js/capture.js";
import {
  CALIBRATION_SECONDS,
  SETTLE_SECONDS,
  STATIONARY_LIMITS,
  assessStationary,
  computeTrack,
} from "../js/fusion.js";

const ORI = [0, 0, 0];

function still(t, bias = 0, mark = "still") {
  return { t, lin: [bias, 0, 0], gyro: [0, 0, 0], ori: ORI, mark };
}

function moving(t, accel = 3, mark = "move") {
  return { t, lin: [accel, 0, 0], gyro: [0, 0, 0], ori: ORI, mark };
}

function feed(session, samples, gps = []) {
  const events = [
    ...samples.map((s) => ({ kind: "m", t: s.t, s })),
    ...gps.map((s) => ({ kind: "g", t: s.t, s })),
  ].sort((a, b) => a.t - b.t);
  for (const event of events) {
    if (event.kind === "m") session.ingestMotion(event.s);
    else session.ingestGps(event.s);
  }
  const end = events.length ? events[events.length - 1].t : 0;
  session.advance(end + 0.05);
}

test("settle window is discarded and t=0 is the calibration start", () => {
  const recorded = [];
  const session = new CaptureSession({ onSample: (s) => recorded.push(s) });
  const samples = [];
  for (let t = 0; t < SETTLE_SECONDS; t += 0.02) samples.push(moving(t, 4, "tap"));
  for (let t = SETTLE_SECONDS; t <= SETTLE_SECONDS + 3; t += 0.02) samples.push(still(t, 0.05, "cal"));
  feed(session, samples);
  assert.equal(session.phase, "logging");
  assert.equal(session.restarts, 0);
  assert.ok(recorded.length > 10);
  assert.ok(recorded.every((s) => s.mark !== "tap"));
  assert.ok(Math.abs(recorded[0].t) < 1e-6, `t0 ${recorded[0].t}`);
  const cal = recorded.filter((s) => s.t <= CALIBRATION_SECONDS + 1e-6);
  assert.ok(cal.length >= STATIONARY_LIMITS.minSamples);
  assert.ok(cal.every((s) => s.mark === "cal"));
  const track = computeTrack(recorded, [], { calibrationSeconds: CALIBRATION_SECONDS });
  assert.equal(track.calibration.stationary, true);
  assert.ok(Math.abs(track.calibration.bias[0] - 0.05) < 0.02, `bias ${track.calibration.bias[0]}`);
  assert.equal(assessStationary(cal).stationary, true);
});

test("movement during calibration restarts the window", () => {
  const recorded = [];
  const session = new CaptureSession({ onSample: (s) => recorded.push(s) });
  const samples = [];
  for (let t = 0; t < SETTLE_SECONDS; t += 0.02) samples.push(still(t, 0, "tap"));
  // First calibration attempt is a real acceleration, so it must be dropped.
  for (let t = SETTLE_SECONDS; t < SETTLE_SECONDS + 0.8; t += 0.02) samples.push(moving(t, 2, "jolt"));
  for (let t = SETTLE_SECONDS + 0.8; t <= SETTLE_SECONDS + 0.8 + CALIBRATION_SECONDS + 0.5; t += 0.02) {
    samples.push(still(t, 0.02, "after"));
  }
  feed(session, samples);
  assert.ok(session.restarts >= 1, `restarts ${session.restarts}`);
  assert.equal(session.phase, "logging");
  assert.ok(recorded.length > 10);
  assert.ok(recorded.every((s) => s.mark !== "jolt" && s.mark !== "tap"));
  assert.ok(recorded[0].t >= -1e-9 && recorded[0].t < 0.05, `t0 ${recorded[0].t}`);
  const track = computeTrack(recorded, [], { calibrationSeconds: CALIBRATION_SECONDS });
  assert.equal(track.calibration.stationary, true);
});

test("three restarts then a moving window is kept", () => {
  const recorded = [];
  const session = new CaptureSession({ onSample: (s) => recorded.push(s) });
  const samples = [];
  for (let t = 0; t < 12; t += 0.02) samples.push(moving(t, 2, "run"));
  feed(session, samples);
  assert.equal(session.restarts, 3);
  assert.equal(session.forced, true);
  assert.equal(session.phase, "logging");
  assert.ok(recorded.some((s) => s.mark === "run"));
  assert.ok(recorded.every((s) => s.t >= -1e-6));
  const track = computeTrack(recorded, [], { calibrationSeconds: CALIBRATION_SECONDS });
  assert.equal(track.calibration.stationary, false);
  assert.ok(track.caveats.some((line) => /moving when logging started/i.test(line)));
});

test("gps during settle is dropped and later fixes are rebased", () => {
  const recorded = [];
  const gps = [];
  const session = new CaptureSession({
    onSample: (s) => recorded.push(s),
    onGps: (fix) => gps.push(fix),
  });
  const samples = [];
  for (let t = 0; t <= SETTLE_SECONDS + CALIBRATION_SECONDS + 0.4; t += 0.02) samples.push(still(t, 0));
  feed(session, samples, [
    { t: 0.3, lat: 1, lon: 2, accuracy: 5 },
    { t: SETTLE_SECONDS + 0.4, lat: 3, lon: 4, accuracy: 6 },
    { t: SETTLE_SECONDS + CALIBRATION_SECONDS + 0.2, lat: 5, lon: 6, accuracy: 7 },
  ]);
  assert.ok(gps.every((fix) => fix.lat !== 1));
  const kept = gps.find((fix) => fix.lat === 3);
  assert.ok(kept, "calibration fix missing");
  assert.ok(Math.abs(kept.t - 0.4) < 0.05, `rebases to ${kept.t}`);
  const after = gps.find((fix) => fix.lat === 5);
  assert.ok(after);
  assert.ok(after.t > CALIBRATION_SECONDS - 0.05);
});

test("calibration off records the tap instead of discarding it", () => {
  const recorded = [];
  const session = new CaptureSession({ calibrate: false, onSample: (s) => recorded.push(s) });
  session.ingestMotion(still(0.05, 1, "tap"));
  session.ingestMotion(still(0.2, 0, "next"));
  assert.equal(session.phase, "logging");
  assert.equal(session.restarts, 0);
  assert.equal(recorded.length, 2);
  assert.equal(recorded[0].mark, "tap");
  assert.ok(recorded[0].t < SETTLE_SECONDS);
});

test("gyro above the stationary limit is movement", () => {
  const samples = [];
  for (let i = 0; i < 20; i++) {
    samples.push({ t: i * 0.05, lin: [0, 0, 0], gyro: [STATIONARY_LIMITS.maxGyroDps + 5, 0, 0], ori: ORI });
  }
  const status = assessStationary(samples);
  assert.equal(status.exceeds, true);
  assert.equal(status.stationary, false);
});
