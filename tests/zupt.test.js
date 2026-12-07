import assert from "node:assert/strict";
import test from "node:test";
import { G0, computeTrack, enuToLatLonAlt } from "../js/fusion.js";
import { replaySession } from "../js/replay.js";
import { buildJson } from "../js/export.js";
import { normalizeSettings } from "../js/settings.js";

const ORIGIN = { lat: 37.4, lon: -122.08, alt: 10 };

function note(name, truth, got) {
  const row = {
    name,
    truth: Math.round(truth * 1000) / 1000,
    got: Math.round(got * 1000) / 1000,
    error: Math.round((got - truth) * 1000) / 1000,
  };
  console.log("ZUPT_ROW " + JSON.stringify(row));
}

function endPos(track) {
  const i = track.east.length - 1;
  return {
    east: track.east[i],
    north: track.north[i],
    up: track.up[i],
    ve: track.ve[i],
    vn: track.vn[i],
    vu: track.vu[i],
    horiz: Math.hypot(track.east[i], track.north[i]),
    pos: Math.hypot(track.east[i], track.north[i], track.up[i]),
  };
}

function flat(t, ax, ay, az, gyro = [0, 0, 0], ori = [0, 0, 0]) {
  return { t, lin: [ax, ay, az], gyro, ori };
}

/** iOS-signed flat sample. ax/ay/az are the true W3C device acceleration. */
function ios(t, ax, ay, az, gyro = [0, 0, 0]) {
  return {
    t,
    lin: [-ax, -ay, -az],
    raw: [-ax, -ay, -(az + G0)],
    gyro,
    ori: [0, 0, 0],
  };
}

function series(fn, tEnd, dt) {
  const motion = [];
  for (let t = 0; t <= tEnd + 1e-9; t += dt) motion.push(fn(t));
  return motion;
}

function fixes(profile, tEnd, step = 1) {
  const gps = [];
  for (let t = 0; t <= tEnd + 1e-9; t += step) {
    const s = profile(t);
    const ll = enuToLatLonAlt(s.east ?? 0, s.north ?? 0, 0, ORIGIN);
    gps.push({
      t,
      lat: ll.lat,
      lon: ll.lon,
      alt: ORIGIN.alt,
      speed: s.speed,
      speedAccuracy: s.speedAccuracy ?? 0.2,
      heading: s.heading ?? 90,
      accuracy: s.accuracy ?? 5,
      altitudeAccuracy: 20,
    });
  }
  return gps;
}

test("still 60 s with a trending bias stays under 5 cm", () => {
  const dt = 1 / 60;
  const bias0 = -0.029;
  const motion = series((t) => {
    const ramp = t <= 1.5 ? 0 : (0.006 * (t - 1.5)) / (60 - 1.5);
    return flat(t, 0, 0, bias0 + ramp);
  }, 60, dt);
  const on = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const off = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5, zupt: false });
  const got = endPos(on).pos;
  note("still 60 s, trending bias", 0, got);
  note("still 60 s, ZUPT off", 0, endPos(off).pos);
  assert.ok(got < 0.05, `expected < 5 cm, got ${got}`);
  assert.ok(endPos(off).pos > 0.5, `ZUPT off should drift, got ${endPos(off).pos}`);
  assert.ok(on.stillFraction > 0.9, `still fraction ${on.stillFraction}`);
  assert.equal(on.detrended, null);
  assert.ok(Math.abs(on.calibration.bias[2] - bias0) < 0.005, `cal bias ${on.calibration.bias[2]}`);
});

test("still phone rotating under the gyro gate stays put", () => {
  const dt = 0.02;
  const motion = series((t) => {
    const ramp = t <= 1.5 ? 0 : (0.004 * (t - 1.5)) / 28.5;
    return flat(t, 0, 0, -0.02 + ramp, [10, 0, 0], [10 * t, 0, 0]);
  }, 30, dt);
  const track = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const got = endPos(track).pos;
  note("still 30 s, yaw 10 deg/s", 0, got);
  assert.ok(got < 0.1, `rotating still moved ${got}`);
  assert.ok(track.stillFraction > 0.8, `still ${track.stillFraction}`);
});

test("iOS-signed still bias is removed in the device frame", () => {
  const dt = 0.02;
  const motion = series((t) => ios(t, 0, 0, -0.029), 8, dt);
  const track = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  assert.equal(track.calibration.frameSign, -1);
  const got = endPos(track).pos;
  note("iOS still 8 s, bias −0.029", 0, got);
  assert.ok(got < 0.05, `iOS still moved ${got}`);
});

test("stepping 1 m/s walk ending mid-stride stays within 1 m", () => {
  const dt = 0.02;
  const tAcc = 1.5;
  const tCoast = 2.5;
  const tEnd = 10.5;
  const motion = series((t) => {
    let ax = 0;
    if (t >= tAcc && t < tCoast) ax = 1;
    else if (t >= tCoast) {
      // Square steps, five samples each way, so the discrete integral is ~0
      // and the spread stays above the stillness gate.
      const k = Math.floor((t - tCoast) / dt);
      ax = Math.floor(k / 5) % 2 === 0 ? 1.2 : -1.2;
    }
    return flat(t, ax, 0, 0);
  }, tEnd, dt);
  const track = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const truth = 0.5 + 8;
  const got = endPos(track).east;
  note("stepping walk, end mid-stride", truth, got);
  assert.ok(Math.abs(got - truth) < 1, `walk error ${got - truth} (east ${got})`);
  assert.ok(Math.abs(endPos(track).ve - 1) < 0.5, `end speed ${endPos(track).ve}`);
  assert.ok(Math.abs(track.accelBias[0]) < 0.15, `bias absorbed the step: ${track.accelBias[0]}`);
});

test("the bias update freezes when the window starts to move", () => {
  const dt = 0.02;
  const motion = series((t) => flat(t, t < 2 ? 0.05 : 2.05, 0, 0), 3.2, dt);
  const track = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  assert.ok(Math.abs(track.accelBias[0] - 0.05) < 0.04, `bias walked into the step: ${track.accelBias[0]}`);
  const truth = 0.5 * 2 * 1.2 * 1.2;
  note("2 m/s² step after a still bias", truth, endPos(track).east);
  assert.ok(Math.abs(endPos(track).east - truth) < 0.6, `step distance ${endPos(track).east}`);
});

test("a walk with a real pause keeps the paused distance", () => {
  const dt = 0.02;
  // still 1.5, accel 1, step 3, brake 1, pause 2, accel 1, step 3.
  const marks = [1.5, 2.5, 5.5, 6.5, 8.5, 9.5, 12.5];
  const motion = series((t) => {
    let ax = 0;
    if (t >= marks[0] && t < marks[1]) ax = 1;
    else if (t >= marks[1] && t < marks[2]) ax = Math.floor((t - marks[1]) / 0.1) % 2 === 0 ? 2 : -2;
    else if (t >= marks[2] && t < marks[3]) ax = -1;
    else if (t >= marks[4] && t < marks[5]) ax = 1;
    else if (t >= marks[5]) ax = Math.floor((t - marks[5]) / 0.1) % 2 === 0 ? 2 : -2;
    return flat(t, ax, 0, 0);
  }, marks[6], dt);
  const track = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const truth = 0.5 + 3 + 0.5 + 0.5 + 3;
  const got = endPos(track).east;
  note("walk with a 2 s pause", truth, got);
  assert.ok(Math.abs(got - truth) < 1, `pause walk error ${got - truth}`);
  assert.ok(track.stillFraction > 0.2, `pause was not detected, still ${track.stillFraction}`);
});

test("fused GPS veto keeps a smooth 1 m/s coast", () => {
  const dt = 0.02;
  const tAcc = 1.5;
  const tCoast = 2.5;
  const tEnd = 22.5;
  const accel = (t) => (t >= tAcc && t < tCoast ? 1 : 0);
  const motion = series((t) => flat(t, accel(t), 0, 0), tEnd, dt);
  const place = (t) => {
    if (t < tAcc) return { east: 0, speed: 0 };
    if (t < tCoast) {
      const u = t - tAcc;
      return { east: 0.5 * u * u, speed: u };
    }
    const u = t - tCoast;
    return { east: 0.5 + u, speed: 1 };
  };
  const gps = fixes((t) => ({ ...place(t), heading: 90, accuracy: 4 }), tEnd);
  const fused = computeTrack(motion, gps, { sensorMode: "fused", calibrationSeconds: 1.5 });
  const imu = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const truth = 20.5;
  note("fused 1 m/s coast", truth, endPos(fused).east);
  note("IMU-only 1 m/s coast (held)", truth, endPos(imu).east);
  assert.ok(Math.abs(endPos(fused).east - truth) < 3, `fused coast ${endPos(fused).east}`);
  assert.ok(Math.abs(endPos(fused).ve - 1) < 0.6, `fused speed ${endPos(fused).ve}`);
  assert.ok(endPos(imu).east < 4, `IMU coast should be held, east ${endPos(imu).east}`);
  assert.ok(Math.abs(endPos(imu).ve) < 0.35, `IMU coast speed ${endPos(imu).ve}`);
  assert.ok(imu.stillFraction > 0.7, `IMU still ${imu.stillFraction}`);
  assert.ok(fused.east[fused.east.length - 1] > imu.east[imu.east.length - 1] + 10);
});

test("a car-like cruise is not frozen when GPS speed is high", () => {
  const dt = 0.05;
  const tAcc = 1.5;
  const tCruise = 5.5;
  const tEnd = 15.5;
  const motion = series((t) => flat(t, t >= tAcc && t < tCruise ? 5 : 0, 0, 0), tEnd, dt);
  const place = (t) => {
    if (t < tAcc) return { east: 0, speed: 0 };
    if (t < tCruise) {
      const u = t - tAcc;
      return { east: 0.5 * 5 * u * u, speed: 5 * u };
    }
    const u = t - tCruise;
    return { east: 40 + 20 * u, speed: 20 };
  };
  const gps = fixes((t) => ({ ...place(t), heading: 90, accuracy: 4 }), tEnd);
  const track = computeTrack(motion, gps, { sensorMode: "fused", calibrationSeconds: 1.5 });
  const truth = 240;
  note("car cruise 20 m/s", truth, endPos(track).east);
  assert.ok(Math.abs(endPos(track).east - truth) < 20, `car east ${endPos(track).east}`);
  assert.ok(endPos(track).ve > 12, `car speed was frozen at ${endPos(track).ve}`);
});

test("indoor GPS wander does not move a still phone", () => {
  const dt = 0.02;
  const tEnd = 30;
  const motion = series((t) => {
    const ramp = t <= 1.5 ? 0 : (0.004 * (t - 1.5)) / (tEnd - 1.5);
    return flat(t, 0, 0, -0.02 + ramp);
  }, tEnd, dt);
  const gps = fixes(
    (t) => ({
      east: 5 * Math.sin(t / 3),
      north: 5 * Math.cos(t / 3),
      speed: 0,
      heading: 0,
      accuracy: 15,
      speedAccuracy: 0.5,
    }),
    tEnd,
  );
  const track = computeTrack(motion, gps, { sensorMode: "fused", calibrationSeconds: 1.5 });
  const got = endPos(track).horiz;
  note("indoor wander ±5 m", 0, got);
  assert.ok(got < 0.25, `wander moved the phone ${got}`);
  assert.ok(track.gpsHeld > 10, `expected held GPS fixes, got ${track.gpsHeld}`);
  let peak = 0;
  for (let i = 0; i < track.east.length; i++) {
    peak = Math.max(peak, Math.hypot(track.east[i], track.north[i]));
  }
  assert.ok(peak < 1, `peak wander ${peak}`);
});

test("GPS position change alone vetoes a false still", () => {
  const dt = 0.02;
  const tEnd = 12;
  const motion = series((t) => flat(t, 0, 0, 0), tEnd, dt);
  const gps = fixes(
    (t) => ({
      east: t < 1.5 ? 0 : 15 * (t - 1.5),
      north: 0,
      speed: null,
      heading: null,
      accuracy: 5,
    }),
    tEnd,
  );
  const track = computeTrack(motion, gps, { sensorMode: "fused", calibrationSeconds: 1.5 });
  const truth = 15 * (tEnd - 1.5);
  note("coast with GPS position only", truth, endPos(track).east);
  // No speed measurement, so the position update only partly follows a 15 m/s jump.
  // It must still move, rather than being held at the origin.
  assert.ok(endPos(track).east > 15, `position veto failed, east ${endPos(track).east}`);
});

test("replaySession runs the same pipeline on an exported JSON session", () => {
  const motion = [];
  for (let t = 0; t <= 20.001; t += 0.05) motion.push(flat(t, 0, 0, t < 1.5 ? -0.029 : -0.02));
  const direct = computeTrack(motion, [], { sensorMode: "motion", calibrationSeconds: 1.5 });
  const session = {
    id: "replay",
    startedAt: 0,
    endedAt: 4000,
    source: "recording",
    settings: { sensorMode: "motion", calibrate: true, zupt: true },
    motion: { t: motion.map((s) => s.t) },
    gps: [],
  };
  // Columnar live-session shape.
  session.motion = {
    t: motion.map((s) => s.t),
    ax: motion.map((s) => s.lin[0]),
    ay: motion.map((s) => s.lin[1]),
    az: motion.map((s) => s.lin[2]),
    ra: motion.map(() => 0),
    rb: motion.map(() => 0),
    rg: motion.map(() => 0),
    alpha: motion.map(() => 0),
    beta: motion.map(() => 0),
    gamma: motion.map(() => 0),
  };
  const fromColumns = replaySession(session);
  assert.ok(Math.abs(endPos(fromColumns).pos - endPos(direct).pos) < 1e-6);

  const exported = JSON.parse(
    buildJson(
      {
        id: "replay",
        startedAt: 0,
        endedAt: 4000,
        source: "recording",
        settings: session.settings,
        motion: session.motion,
        gps: [],
      },
      direct,
    ),
  );
  const fromJson = replaySession(exported);
  assert.equal(fromJson.zuptEnabled, true);
  assert.ok(Math.abs(endPos(fromJson).pos - endPos(direct).pos) < 1e-6);
  const heldOff = replaySession(exported, { zupt: false });
  assert.equal(heldOff.zuptEnabled, false);
  assert.ok(endPos(heldOff).pos > endPos(fromJson).pos + 0.05);
});

test("zero-velocity correction defaults on", () => {
  const settings = normalizeSettings({ sensorMode: "fused", calibrate: true });
  assert.equal(settings.zupt, true);
  assert.equal(normalizeSettings({ zupt: false }).zupt, false);
});
