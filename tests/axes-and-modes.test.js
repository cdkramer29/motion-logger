import assert from "node:assert/strict";
import test from "node:test";
import { G0, computeTrack, enuToLatLonAlt } from "../js/fusion.js";

const FLAT = [0, 0, 0];
const ORIGIN = { lat: 37.4, lon: -122.08, alt: 10 };

function close(actual, expected, tol, msg) {
  assert.ok(Math.abs(actual - expected) <= tol, `${msg || ""} expected ${expected} ± ${tol}, got ${actual}`);
}

/** True W3C device acceleration, reported the way iOS Safari does (negated). */
function ios(t, ax, ay, az) {
  return {
    t,
    lin: [-ax, -ay, -az],
    raw: [-ax, -ay, -(az + G0)],
    gyro: [0, 0, 0],
    ori: FLAT,
  };
}

function android(t, ax, ay, az) {
  return {
    t,
    lin: [ax, ay, az],
    raw: [ax, ay, az + G0],
    gyro: [0, 0, 0],
    ori: FLAT,
  };
}

function runPush(factory, ax, ay, az) {
  const motion = [];
  const dt = 0.02;
  let t = 0;
  for (; t <= 1.2; t += dt) motion.push(factory(t, 0, 0, 0));
  const t1 = t;
  for (; t <= t1 + 2; t += dt) motion.push(factory(t, ax, ay, az));
  return computeTrack(motion, [], { calibrationSeconds: 1.0 });
}

test("flat phone facing north, push toward the top edge is +North on iOS", () => {
  const track = runPush(ios, 0, 1, 0);
  const last = track.north.length - 1;
  close(track.north[last], 2, 0.35, "north");
  close(track.east[last], 0, 0.25, "east");
  close(track.up[last], 0, 0.25, "up");
  assert.ok(track.north[last] > 0, "north should be positive");
  assert.equal(track.calibration.frameSign, -1);
});

test("lifting a flat iPhone is +Up", () => {
  const track = runPush(ios, 0, 0, 1);
  const last = track.up.length - 1;
  close(track.up[last], 2, 0.35, "up");
  close(track.north[last], 0, 0.25, "north");
  close(track.east[last], 0, 0.25, "east");
  assert.ok(track.up[last] > 0);
});

test("Android specific-force push toward the top is also +North", () => {
  const track = runPush(android, 0, 1, 0);
  const last = track.north.length - 1;
  close(track.north[last], 2, 0.35, "north");
  assert.equal(track.calibration.frameSign, 1);
  assert.equal(track.calibration.convention, "specific");
});

test("iOS IMU and GPS agree that walking north is +North", () => {
  const motion = [];
  const dt = 0.05;
  let t = 0;
  for (; t <= 1.2; t += dt) motion.push(ios(t, 0, 0, 0));
  const t1 = t;
  for (; t <= t1 + 2; t += dt) motion.push(ios(t, 0, 1, 0));
  for (; t <= t1 + 6; t += dt) motion.push(ios(t, 0, 0, 0));
  // 2 s at 1 m/s² then 4 s coast → 10 m north, 2 m/s.
  const gps = [];
  const profile = (time) => {
    const u = Math.max(0, time - 1.2);
    if (u < 2) return { p: 0.5 * u * u, v: u };
    return { p: 2 + 2 * (u - 2), v: 2 };
  };
  for (let gt = 0.4; gt <= t; gt += 1) {
    const { p, v } = profile(gt);
    const ll = enuToLatLonAlt(0, p, 0, ORIGIN);
    gps.push({
      t: gt,
      lat: ll.lat,
      lon: ll.lon,
      alt: ORIGIN.alt,
      speed: v,
      heading: 0,
      accuracy: 4,
      altitudeAccuracy: 12,
    });
  }
  const track = computeTrack(motion, gps, { calibrationSeconds: 1.0 });
  const last = track.north.length - 1;
  assert.ok(track.north[last] > 6, `fused north ${track.north[last]}`);
  close(track.east[last], 0, 3, "east");
  assert.equal(track.mode, "fused");
});

test("GPS-only mode walks north and labels differentiated acceleration", () => {
  const gps = [];
  for (let i = 0; i <= 10; i++) {
    const ll = enuToLatLonAlt(0, i * 2, 0, ORIGIN);
    gps.push({
      t: i,
      lat: ll.lat,
      lon: ll.lon,
      alt: ORIGIN.alt,
      speed: 2,
      heading: 0,
      accuracy: 5,
      altitudeAccuracy: 4,
    });
  }
  const track = computeTrack([], gps, { sensorMode: "gps" });
  close(track.north[track.north.length - 1], 20, 0.2, "north");
  close(track.east[track.east.length - 1], 0, 0.2, "east");
  close(track.vn[track.vn.length - 1], 2, 0.05, "vn");
  assert.equal(track.sensorMode, "gps");
  assert.ok(track.caveats.some((line) => /GPS only/.test(line)));
  assert.ok(track.caveats.some((line) => /not the accelerometer/.test(line)));
});

test("motion-only mode ignores GPS and can still detrend a stop", () => {
  const motion = [];
  const dt = 0.02;
  let t = 0;
  const phases = [
    { dur: 1.2, a: 0 },
    { dur: 2, a: 1 },
    { dur: 2, a: -1 },
    { dur: 1.2, a: 0 },
  ];
  for (const seg of phases) {
    const end = t + seg.dur;
    for (; t <= end + 1e-9; t += dt) motion.push(android(t, 0, seg.a, 0));
    t = end;
  }
  const bogus = enuToLatLonAlt(400, 0, 0, ORIGIN);
  const gps = [{ t: 2, lat: bogus.lat, lon: bogus.lon, alt: 10, speed: 30, heading: 90, accuracy: 5, altitudeAccuracy: 5 }];
  const track = computeTrack(motion, gps, { sensorMode: "motion", calibrationSeconds: 1.0 });
  assert.ok(Math.abs(track.east[track.east.length - 1]) < 2, `east ${track.east.at(-1)}`);
  assert.ok(track.north[track.north.length - 1] > 0.5);
  assert.equal(track.gpsUsed, 0);
  assert.ok(track.caveats.some((line) => /Motion sensors only/.test(line)));
});

test("turning calibration off leaves bias in and says so, but keeps iOS north positive", () => {
  const motion = [];
  const dt = 0.05;
  // Reported iOS bias of −0.12 y is a true +0.12 y bias. A later true +north push must stay +north.
  let t = 0;
  for (; t <= 1.2; t += dt) motion.push(ios(t, 0, 0.12, 0));
  const pushStart = t;
  for (; t <= pushStart + 1; t += dt) motion.push(ios(t, 0, 1.12, 0));
  const skipped = computeTrack(motion, [], { calibrationSkipped: true });
  const calibrated = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  assert.equal(skipped.calibrationSkipped, true);
  assert.ok(skipped.caveats.some((line) => /Calibration was turned off/.test(line)));
  assert.ok(skipped.north[skipped.north.length - 1] > 0, "skipped north sign");
  assert.ok(calibrated.north[calibrated.north.length - 1] > 0, "calibrated north sign");
  assert.ok(
    skipped.north[skipped.north.length - 1] > calibrated.north[calibrated.north.length - 1] + 0.05,
    "unremoved bias should drift farther north",
  );
});
