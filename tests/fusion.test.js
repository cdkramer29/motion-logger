import assert from "node:assert/strict";
import test from "node:test";
import {
  AxisKF,
  G0,
  alphaFromCompassHeading,
  computeTrack,
  deviceToEnu,
  dot,
  enuToLatLonAlt,
  latLonAltToEnu,
  mulMatVec,
  norm,
  transpose,
} from "../js/fusion.js";
import { generateDemo, routeFrame, routePerimeter, alongTrack } from "../js/demo.js";
import { convert, formatDistance } from "../js/units.js";

const ORI_FLAT = [0, 0, 0];

function close(actual, expected, tol, msg) {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${msg || ""} expected ${expected} ± ${tol}, got ${actual}`,
  );
}

function pushFlat(motion, t, ax, ay = 0, az = 0, extra = {}) {
  motion.push({
    t,
    lin: [ax, ay, az],
    gyro: extra.gyro ?? [0, 0, 0],
    ori: extra.ori ?? ORI_FLAT,
    raw: extra.raw ?? null,
  });
}

/** Piecewise-constant device-x acceleration on a flat phone. */
function scriptX(segments, dt = 0.02) {
  const motion = [];
  let t = 0;
  for (const seg of segments) {
    const end = t + seg.dur;
    for (; t <= end + 1e-9; t += dt) {
      pushFlat(motion, t, seg.a + (seg.bias || 0), 0, 0, seg);
    }
    t = end;
  }
  return motion;
}

test("device axes map to East North Up", () => {
  const I = deviceToEnu(0, 0, 0);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) close(I[r][c], r === c ? 1 : 0, 1e-12);
  }
  // Upright, top up, back of the phone facing north (user looking north).
  const R = deviceToEnu(0, 90, 0);
  const east = mulMatVec(R, [1, 0, 0]);
  const up = mulMatVec(R, [0, 1, 0]);
  const out = mulMatVec(R, [0, 0, 1]);
  close(east[0], 1, 1e-9, "x");
  close(norm(east), 1, 1e-9);
  close(up[2], 1, 1e-9, "y up");
  close(out[1], -1, 1e-9, "z south");
  // Round trip.
  const v = [0.2, -0.4, 0.7];
  const back = mulMatVec(transpose(R), mulMatVec(R, v));
  close(back[0], v[0], 1e-9);
  close(back[1], v[1], 1e-9);
  close(back[2], v[2], 1e-9);
});

test("compass heading converts to W3C alpha", () => {
  close(alphaFromCompassHeading(0), 0, 1e-9);
  close(alphaFromCompassHeading(90), 270, 1e-9);
  close(alphaFromCompassHeading(270), 90, 1e-9);
});

test("local ENU round trip", () => {
  const origin = { lat: 37.4, lon: -122.08, alt: 10 };
  const enu = latLonAltToEnu(origin.lat + 0.001, origin.lon + 0.001, 25, origin);
  const north = (0.001 * Math.PI) / 180 * 6378137;
  close(enu[1], north, 0.05, "north");
  assert.ok(enu[0] > 80 && enu[0] < 100, `east ${enu[0]}`);
  close(enu[2], 15, 1e-6, "up");
  const back = enuToLatLonAlt(enu[0], enu[1], enu[2], origin);
  close(back.lat, origin.lat + 0.001, 1e-10);
  close(back.lon, origin.lon + 0.001, 1e-10);
  close(back.alt, 25, 1e-6);
});

test("Kalman axis stays consistent and positive", () => {
  const k = new AxisKF(0, 0, 0.01, 0.01);
  k.predict(1, 2, 0.1);
  close(k.p, 2, 1e-9, "p");
  close(k.v, 2, 1e-9, "v");
  assert.ok(k.Ppp > 0 && k.Pvv > 0);
  const m = new AxisKF(0, 0, 100, 1);
  m.updatePos(10, 1);
  close(m.p, 10 * (100 / 101), 1e-6, "meas");
  assert.ok(m.Ppp > 0 && m.Pvv > 0);
  for (let i = 0; i < 50; i++) m.updatePos(10, 1);
  close(m.p, 10, 0.02);
  assert.ok(m.Ppp > 0 && m.Pvv > 0 && Number.isFinite(m.Ppv));
});

const SPIN = [0, 0, 30];

test("flat east run matches the analytic 56 m profile", () => {
  const motion = scriptX([
    { dur: 1.2, a: 0 },
    { dur: 4, a: 1, gyro: SPIN },
    { dur: 10, a: 0, gyro: SPIN },
    { dur: 4, a: -1, gyro: SPIN },
    { dur: 1.0, a: 0 },
  ]);
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  const last = track.east.length - 1;
  close(track.east[last], 56, 0.6, "east");
  close(track.north[last], 0, 0.05, "north");
  close(track.ve[last], 0, 0.15, "vend");
  assert.equal(track.mode, "imu-only");
  assert.ok(track.calibration.stationary);
});

test("a smooth IMU coast is held, because it looks the same as sitting still", () => {
  const motion = scriptX([
    { dur: 1.2, a: 0 },
    { dur: 2, a: 1 },
    { dur: 8, a: 0 },
  ]);
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  const last = track.east.length - 1;
  // Without a GPS speed or a real acceleration, the coast is a zero-velocity update.
  assert.ok(track.east[last] < 5, `coast should be held, east ${track.east[last]}`);
  assert.ok(Math.abs(track.ve[last]) < 0.35, `coast speed ${track.ve[last]}`);
  assert.equal(track.detrended, null);
  assert.ok(track.caveats.some((line) => /indistinguishable from sitting still/.test(line)));
});

test("startup bias is removed by the opening calibration", () => {
  const bias = 0.12;
  const motion = scriptX([
    { dur: 1.2, a: 0, bias },
    { dur: 2, a: 1, bias, gyro: SPIN },
    { dur: 3, a: 0, bias, gyro: SPIN },
    { dur: 2, a: -1, bias, gyro: SPIN },
    { dur: 1.2, a: 0, bias },
  ]);
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  const last = track.east.length - 1;
  // Truth without bias: accel 2s, coast 3s, brake 2s → 10 m, back at rest.
  close(track.east[last], 10, 0.6, "biased end");
  close(track.ve[last], 0, 0.2, "biased vend");
  const peak = Math.max(...track.east);
  assert.ok(peak > 8.5 && peak < 11.5, `peak ${peak}`);
  close(track.calibration.bias[0], bias, 0.02, "bias");
});

test("a bias that appears after calibration is not removed after the fact", () => {
  const motion = scriptX([
    { dur: 1.2, a: 0, bias: 0 },
    { dur: 2, a: 1, bias: 0.08, gyro: SPIN },
    { dur: 3, a: 0, bias: 0.08, gyro: SPIN },
    { dur: 2, a: -1, bias: 0.08, gyro: SPIN },
    { dur: 1.2, a: 0, bias: 0.08 },
  ]);
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  assert.equal(track.detrended, null);
  const last = track.east.length - 1;
  // The final still zeros velocity. It does not rewrite the path, so the
  // 0.08 m/s² that showed up after calibration is still in the position.
  close(track.ve[last], 0, 0.3, "end speed");
  assert.ok(Math.abs(track.east[last] - 10) > 0.4, `expected the extra bias to remain, east ${track.east[last]}`);

  const turning = scriptX([
    { dur: 1.2, a: 0, bias: 0 },
    { dur: 2, a: 1, bias: 0.08, gyro: SPIN },
    { dur: 6, a: 0, bias: 0.08, gyro: SPIN },
  ]);
  const open = computeTrack(turning, [], { calibrationSeconds: 1.0 });
  assert.ok(open.ve[open.ve.length - 1] > 1.6, `turning coast speed ${open.ve[open.ve.length - 1]}`);
});

test("upright phone: device +y acceleration is world Up", () => {
  const ori = [0, 90, 0];
  const motion = [];
  const dt = 0.02;
  let t = 0;
  for (; t <= 1.2; t += dt) pushFlat(motion, t, 0, 0, 0, { ori });
  const t1 = t;
  for (; t <= t1 + 2; t += dt) pushFlat(motion, t, 0, 1, 0, { ori });
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  const last = track.up.length - 1;
  close(track.up[last], 2, 0.25, "up");
  close(track.east[last], 0, 0.15, "east");
  close(track.north[last], 0, 0.15, "north");
  close(track.vu[last], 2, 0.15, "vu");
});

test("iOS and specific-force raw accelerometers agree", () => {
  function run(convention) {
    const motion = [];
    const dt = 0.02;
    let t = 0;
    // iOS negates the whole vector: a true +ax push is reported as −ax, and
    // rest gravity is −g on z. Android reports specific force, +g on z.
    const rawFor = (ax) =>
      convention === "ios" ? [-ax, 0, -G0] : [ax, 0, G0];
    for (; t <= 1.2; t += dt) {
      motion.push({ t, raw: rawFor(0), gyro: [0, 0, 0], ori: ORI_FLAT });
    }
    const t1 = t;
    for (; t <= t1 + 2; t += dt) {
      motion.push({ t, raw: rawFor(1), gyro: [0, 0, 0], ori: ORI_FLAT });
    }
    return computeTrack(motion, [], { calibrationSeconds: 1.0 });
  }
  for (const name of ["ios", "specific"]) {
    const track = run(name);
    const last = track.east.length - 1;
    close(track.east[last], 2, 0.3, name);
    close(track.ve[last], 2, 0.2, name + " v");
    assert.equal(track.calibration.convention, name === "ios" ? "gravity" : "specific");
  }
});

test("raw readings in units of g are scaled to m/s²", () => {
  const motion = [];
  const dt = 0.02;
  let t = 0;
  const axG = 1 / G0;
  for (; t <= 1.2; t += dt) {
    motion.push({ t, raw: [0, 0, -1], gyro: [0, 0, 0], ori: ORI_FLAT });
  }
  const t1 = t;
  for (; t <= t1 + 2; t += dt) {
    motion.push({ t, raw: [-axG, 0, -1], gyro: [0, 0, 0], ori: ORI_FLAT });
  }
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  close(track.east[track.east.length - 1], 2, 0.35, "g-scale");
  assert.equal(track.calibration.sensorScale, G0);
});

test("device-frame bias still comes off after the phone yaws", () => {
  const bias = [0.1, -0.05, 0.02];
  const ori0 = [270, 90, 0];
  const ori1 = [0, 90, 0];
  const R1 = deviceToEnu(ori1[0], ori1[1], ori1[2]);
  // Accelerate toward geographic north at 1 m/s² in the new attitude.
  const aDev = mulMatVec(transpose(R1), [0, 1, 0]);
  const motion = [];
  const dt = 0.02;
  let t = 0;
  for (; t <= 1.2; t += dt) {
    motion.push({
      t,
      lin: bias.slice(),
      gyro: [0, 0, 0],
      ori: ori0,
    });
  }
  const t1 = t;
  for (; t <= t1 + 2; t += dt) {
    motion.push({
      t,
      lin: [aDev[0] + bias[0], aDev[1] + bias[1], aDev[2] + bias[2]],
      gyro: [0, 0, 0],
      ori: ori1,
    });
  }
  const track = computeTrack(motion, [], { calibrationSeconds: 1.0 });
  const last = track.north.length - 1;
  close(track.north[last], 2, 0.35, "north");
  close(track.east[last], 0, 0.35, "east");
  close(track.up[last], 0, 0.35, "up");
  close(dot(track.calibration.bias, [1, 0, 0]), bias[0], 0.03);
});

test("poor GPS does not drag a 3 m motion off the IMU", () => {
  const motion = scriptX([
    { dur: 1.2, a: 0 },
    { dur: 2, a: 0 },
    { dur: 3, a: 0 },
  ]);
  // Rebuild as a north move of 3 m: accel 1 for ~2.45 s is awkward.
  // Use ay on a flat phone: 1.5 m/s² for 2 s → 3 m if we stop, v=3 then brake.
  const move = [];
  const dt = 0.02;
  let t = 0;
  const phases = [
    { dur: 1.2, a: 0 },
    { dur: 2, a: 1 },
    { dur: 2, a: -1 },
    { dur: 1.0, a: 0 },
  ];
  for (const seg of phases) {
    const end = t + seg.dur;
    for (; t <= end + 1e-9; t += dt) {
      move.push({ t, lin: [0, seg.a, 0], gyro: [0, 0, 0], ori: ORI_FLAT });
    }
    t = end;
  }
  const origin = { lat: 37.5, lon: -122, alt: 0 };
  const gps = [];
  // Truth north is 2 m at the end (1 m/s² * 2 s → v=2, p=2, brake mirrors it, end p=2).
  // 0.5*1*4 = 2 during accel, brake adds 2*2 - 2 = 2, end at 4? Let's not guess.
  const imu = computeTrack(move, [], { calibrationSeconds: 1.0 });
  const endN = imu.north[imu.north.length - 1];
  for (let gt = 0.5; gt < move[move.length - 1].t; gt += 1) {
    const j = Math.round(gt / dt);
    const truthE = 0;
    const truthN = imu.north[Math.min(j, imu.north.length - 1)];
    // 12 m of noise, reported accuracy 30 m.
    const ll = enuToLatLonAlt(truthE + 12 * Math.sin(gt * 3), truthN - 9, 0, origin);
    gps.push({
      t: gt,
      lat: ll.lat,
      lon: ll.lon,
      alt: 0,
      speed: null,
      heading: null,
      accuracy: 30,
      altitudeAccuracy: 40,
    });
  }
  const fused = computeTrack(move, gps, { calibrationSeconds: 1.0 });
  const last = fused.north.length - 1;
  close(fused.north[last], endN, 1.0, "imu holds");
  close(fused.east[last], 0, 1.0, "east holds");
  assert.ok(fused.gpsUsed > 1);
});

test("GPS corrects a large walk when calibration cannot see the bias", () => {
  const dt = 0.05;
  const motion = [];
  const bias = 0.08;
  let t = 0;
  const phases = [
    { dur: 2, a: 2.5 },
    { dur: 76, a: 0 },
    { dur: 2, a: -2.5 },
  ];
  for (const seg of phases) {
    const end = t + seg.dur;
    for (; t <= end + 1e-9; t += dt) {
      motion.push({
        t,
        lin: [seg.a + bias, 0, 0],
        gyro: [0, 0, 0],
        ori: ORI_FLAT,
      });
    }
    t = end;
  }
  const imu = computeTrack(motion, [], { calibrationSeconds: 0 });
  const end = motion[motion.length - 1].t;
  // Truth is 400 m: 0.5*2.5*4 + 5*76 + (5*2 - 0.5*2.5*4) = 5 + 380 + 5.
  const truth = 400;
  assert.ok(
    Math.abs(imu.east[imu.east.length - 1] - truth) > 80,
    `IMU-only should drift, got ${imu.east[imu.east.length - 1]}`,
  );

  const origin = { lat: 37.5, lon: -122.1, alt: 30 };
  const gps = [];
  // Analytic truth position of the unbiased profile.
  const profile = (time) => {
    if (time < 2) {
      const a = 2.5;
      return { p: 0.5 * a * time * time, v: a * time };
    }
    if (time < 78) {
      const u = time - 2;
      return { p: 5 + 5 * u, v: 5 };
    }
    const u = Math.min(time - 78, 2);
    return { p: 5 + 5 * 76 + 5 * u - 0.5 * 2.5 * u * u, v: 5 - 2.5 * u };
  };
  for (let gt = 0.3; gt <= end; gt += 1) {
    const { p, v } = profile(gt);
    const noisy = p + 2 * Math.sin(gt * 1.7);
    const ll = enuToLatLonAlt(noisy, 0.5 * Math.cos(gt), 30, origin);
    const heading = 90;
    gps.push({
      t: gt,
      lat: ll.lat,
      lon: ll.lon,
      alt: ll.alt,
      speed: Math.max(0, v),
      heading,
      accuracy: 5,
      altitudeAccuracy: 12,
    });
  }
  const fused = computeTrack(motion, gps, { calibrationSeconds: 0 });
  const got = fused.east[fused.east.length - 1];
  close(got, truth, 18, "gps end");
  assert.equal(fused.mode, "fused");
  assert.ok(fused.gpsUsed > 10);
});

test("time gaps are not integrated and GPS outliers are dropped", () => {
  const motion = [];
  const dt = 0.02;
  for (let t = 0; t <= 1; t += dt) {
    motion.push({ t, lin: [0, 0, 0], gyro: [0, 0, 0], ori: ORI_FLAT });
  }
  for (let t = 6; t <= 7; t += dt) {
    motion.push({ t, lin: [1, 0, 0], gyro: [0, 0, 0], ori: ORI_FLAT });
  }
  const origin = { lat: 10, lon: 10, alt: 0 };
  const gps = [
    { t: 0.2, ...enuToLatLonAlt(0, 0, 0, origin), lat: origin.lat, lon: origin.lon, alt: 0, speed: 0, heading: 0, accuracy: 5, altitudeAccuracy: 8 },
  ];
  // The helper above double-sets lat. Build fixes explicitly.
  gps.length = 0;
  const fix = (t, e, n) => {
    const ll = enuToLatLonAlt(e, n, 0, origin);
    return { t, lat: ll.lat, lon: ll.lon, alt: 0, speed: 0, heading: 0, accuracy: 5, altitudeAccuracy: 10 };
  };
  gps.push(fix(0.2, 0, 0));
  gps.push(fix(0.6, 500, 20));
  gps.push(fix(0.9, 1, -1));
  const track = computeTrack(motion, gps, { calibrationSeconds: 0.8 });
  assert.ok(track.gaps >= 1, `gaps ${track.gaps}`);
  assert.ok(track.gpsRejected >= 1, `rejected ${track.gpsRejected}`);
  const atGap = track.t.findIndex((t) => t >= 6);
  close(track.east[atGap], 0, 3, "held across gap");
  const last = track.east[track.east.length - 1];
  // 1 s of 1 m/s² after the gap → about 0.5 m, plus a small GPS pull toward ~1 m.
  assert.ok(last > -1 && last < 6, `end ${last}`);
});

test("demo route closes and the fused lap follows it", () => {
  const P = routePerimeter();
  const end = routeFrame(P);
  close(end.e, 0, 1e-6, "close e");
  close(end.n, 0, 1e-6, "close n");
  const mid = alongTrack(20, 40, P);
  assert.ok(mid.s > P * 0.4 && mid.s < P * 0.6, `mid s ${mid.s}`);
  close(alongTrack(0, 40, P).v, 0, 1e-9);
  close(alongTrack(40, 40, P).s, P, 1e-6);
  close(alongTrack(40, 40, P).v, 0, 1e-6);

  const demo = generateDemo({ noise: 0, seed: 3, deviceBias: [0.03, -0.02, 0.01] });
  const track = computeTrack(demo.motion, demo.gps, { calibrationSeconds: 1.2 });
  assert.equal(track.mode, "fused");
  assert.ok(track.calibration.stationary, "demo start should be still");
  let se = 0;
  let sn = 0;
  let su = 0;
  const n = Math.min(track.t.length, demo.truth.length);
  // Align the constant origin offset from the first noisy... noise is 0, but the
  // first GPS fix defines the origin at the KF position then, which is ~0.
  for (let i = 0; i < n; i++) {
    se += (track.east[i] - demo.truth[i].east) ** 2;
    sn += (track.north[i] - demo.truth[i].north) ** 2;
    su += (track.up[i] - demo.truth[i].up) ** 2;
  }
  const rmse = Math.sqrt((se + sn + su) / n);
  assert.ok(rmse < 6, `demo rmse ${rmse}`);
  close(track.summary.distanceGround, P, P * 0.2, "distance");
  close(track.summary.displacementGround, 0, 6, "closure");
  assert.ok(track.summary.duration > 40);
  assert.ok(track.summary.sampleRate > 40);
  assert.ok(track.summary.maxAccelG < 2);
  assert.ok(track.summary.peakG > 0.8 && track.summary.peakG < 2.5, `peak g ${track.summary.peakG}`);
});

test("clean demo without GPS is mostly held, because a smooth lap looks still", () => {
  const demo = generateDemo({
    noise: 0,
    gpsSigma: 0,
    deviceBias: [0.02, 0, 0],
    channels: "raw-ios",
  });
  const motion = demo.motion.map((s) => ({ ...s, lin: null }));
  const track = computeTrack(motion, [], { calibrationSeconds: 1.2 });
  assert.equal(track.calibration.convention, "gravity");
  assert.equal(track.mode, "imu-only");
  assert.equal(track.detrended, null);
  // Straights have almost no acceleration and no yaw, so zero-velocity updates
  // hold them. That is the IMU-only coast limitation, not a closed rectangle.
  assert.ok(track.stillFraction > 0.4, `still ${track.stillFraction}`);
  assert.ok(track.summary.distanceGround < routePerimeter() * 0.75, `distance ${track.summary.distanceGround}`);
  const off = computeTrack(motion, [], { calibrationSeconds: 1.2, zupt: false });
  assert.equal(off.zuptEnabled, false);
  assert.ok(off.stillFraction > 0.4, `detected still while off ${off.stillFraction}`);
  assert.ok(off.summary.distanceGround > track.summary.distanceGround);
  assert.ok(off.caveats.some((line) => /Zero-velocity correction was off/.test(line)));
});

test("unit toggle conversions", () => {
  const mph = convert(1, "mps", "imperial");
  close(mph.value, 2.2369362920544025, 1e-9);
  assert.equal(mph.unit, "mph");
  const ft = convert(1, "m", "imperial");
  close(ft.value, 3.280839895, 1e-6);
  const g = convert(G0, "mps2", "metric", "g");
  close(g.value, 1, 1e-9);
  assert.equal(g.unit, "g");
  const km = formatDistance(2500, "metric");
  assert.equal(km.unit, "km");
  close(km.value, 2.5, 1e-9);
  const mi = formatDistance(1609.344, "imperial");
  assert.equal(mi.unit, "mi");
  close(mi.value, 1, 1e-3);
});
