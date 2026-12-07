/**
 * Physically consistent iOS DeviceMotion samples from a ground-truth
 * trajectory and attitude. Acceleration is expressed in the device frame and
 * then negated, which is how Safari reports it. Orientation is the same
 * alpha/beta/gamma the fusion matrix consumes.
 */

import { G0, deviceToEnu, enuToLatLonAlt, mulMatVec, transpose } from "../js/fusion.js";

function wrap360(deg) {
  const x = deg % 360;
  return x < 0 ? x + 360 : x;
}

function mulMat(a, b) {
  const o = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      o[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
    }
  }
  return o;
}

/** Body rate [alpha, beta, gamma] deg/s between two device-to-ENU matrices. */
function bodyRateDeg(prev, next, dt) {
  const dR = mulMat(transpose(prev), next);
  const wx = (dR[2][1] - dR[1][2]) / (2 * dt);
  const wy = (dR[0][2] - dR[2][0]) / (2 * dt);
  const wz = (dR[1][0] - dR[0][1]) / (2 * dt);
  const toDeg = 180 / Math.PI;
  return [wz * toDeg, wx * toDeg, wy * toDeg];
}

function mulberry32(seed) {
  let a = seed >>> 0;
  return function rand() {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function gauss(rng) {
  const u = Math.max(rng(), 1e-12);
  const v = rng();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

/**
 * @param {object} spec
 * @param {number} [spec.dt]
 * @param {number} spec.tEnd
 * @param {(t:number)=>{alpha:number,beta:number,gamma:number}} spec.attitude degrees, unwrapped ok
 * @param {(t:number)=>number[]} spec.worldAccel ENU m/s², kinematic
 * @param {(t:number)=>{east:number,north:number,up:number,ve:number,vn:number,vu:number}} spec.truth
 * @param {object} [spec.error]
 * @param {boolean} [spec.gps]
 */
export function synthesize(spec) {
  const dt = spec.dt ?? 0.02;
  const err = spec.error || {};
  const fs = 1 / dt;
  const sigma = (err.accelNoiseDensity ?? 0) * Math.sqrt(fs / 2);
  const bias = err.bias || [0, 0, 0];
  const oriLatency = err.oriLatency ?? 0;
  const gyroLatency = err.gyroLatency ?? 0;
  const heading = err.heading ?? 0;
  const tiltBeta = err.tiltBeta ?? 0;
  const tiltGamma = err.tiltGamma ?? 0;
  const rng = mulberry32(err.seed ?? 1);
  const motion = [];
  const truth = { t: [], east: [], north: [], up: [], ve: [], vn: [], vu: [] };
  const gps = [];
  let prevGyroR = null;

  for (let t = 0; t <= spec.tEnd + 1e-9; t += dt) {
    const att = spec.attitude(Math.max(0, t));
    const reported = spec.attitude(Math.max(0, t - oriLatency));
    const gyroAtt = spec.attitude(Math.max(0, t - gyroLatency));
    const R = deviceToEnu(att.alpha, att.beta, att.gamma);
    const aWorld = spec.worldAccel(t);
    const aDevice = mulMatVec(transpose(R), aWorld);
    const n = sigma ? [gauss(rng) * sigma, gauss(rng) * sigma, gauss(rng) * sigma] : [0, 0, 0];
    const meas = [aDevice[0] + bias[0] + n[0], aDevice[1] + bias[1] + n[1], aDevice[2] + bias[2] + n[2]];
    const up = mulMatVec(transpose(R), [0, 0, 1]);
    // iOS: both channels negated vs the W3C device frame.
    const lin = [-meas[0], -meas[1], -meas[2]];
    const raw = [-(meas[0] + G0 * up[0]), -(meas[1] + G0 * up[1]), -(meas[2] + G0 * up[2])];
    const Rnow = deviceToEnu(gyroAtt.alpha, gyroAtt.beta, gyroAtt.gamma);
    let gyro = [0, 0, 0];
    if (prevGyroR) gyro = bodyRateDeg(prevGyroR, Rnow, dt);
    prevGyroR = Rnow;
    motion.push({
      t,
      lin,
      raw,
      gyro,
      ori: [wrap360(reported.alpha + heading), reported.beta + tiltBeta, reported.gamma + tiltGamma],
    });
    const tr = spec.truth(t);
    truth.t.push(t);
    truth.east.push(tr.east);
    truth.north.push(tr.north);
    truth.up.push(tr.up);
    truth.ve.push(tr.ve);
    truth.vn.push(tr.vn);
    truth.vu.push(tr.vu);
    if (spec.gps && Math.abs(t / 1 - Math.round(t / 1)) < dt * 0.51) {
      const origin = spec.origin || { lat: 37.4, lon: -122.08, alt: 12 };
      const ll = enuToLatLonAlt(tr.east, tr.north, tr.up, origin);
      const speed = Math.hypot(tr.ve, tr.vn);
      const course = (Math.atan2(tr.ve, tr.vn) * 180) / Math.PI;
      gps.push({
        t,
        lat: ll.lat,
        lon: ll.lon,
        alt: ll.alt,
        speed,
        heading: (course + 360) % 360,
        accuracy: spec.gpsAccuracy ?? 5,
        altitudeAccuracy: spec.altitudeAccuracy ?? 12,
      });
    }
  }
  return { motion, gps, truth, dt };
}

export function zeros() {
  return { east: 0, north: 0, up: 0, ve: 0, vn: 0, vu: 0 };
}
