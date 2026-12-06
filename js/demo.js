/**
 * Synthetic walk used by the Simulate button, screenshots, and tests.
 * The phone is held nearly upright. Device-frame acceleration is the world
 * acceleration rotated by the same matrix the fusion inverts, plus an
 * iOS-style gravity vector on the raw channel.
 */

import {
  G0,
  add,
  deviceToEnu,
  enuToLatLonAlt,
  mulMatVec,
  transpose,
} from "./fusion.js";

export const ROUTE = { L: 16, W: 10, R: 3 };

export function routePerimeter(route = ROUTE) {
  const arc = (Math.PI * route.R) / 2;
  return 2 * route.L + 2 * route.W + 4 * arc;
}

/** Point and heading (radians, 0 = east, counter-clockwise) at distance s. */
export function routeFrame(s, route = ROUTE) {
  const { L, W, R } = route;
  const arc = (Math.PI * R) / 2;
  const P = 2 * L + 2 * W + 4 * arc;
  if (s <= 0) return { e: 0, n: 0, h: 0, curv: 0 };
  if (s >= P - 1e-6) return { e: 0, n: 0, h: 0, curv: 0 };
  const segs = [L, arc, W, arc, L, arc, W, arc];
  let remain = s;
  let idx = 0;
  while (idx < segs.length - 1 && remain > segs[idx]) {
    remain -= segs[idx];
    idx++;
  }
  const u = segs[idx] === 0 ? 0 : remain / segs[idx];
  if (idx === 0) return { e: remain, n: 0, h: 0, curv: 0 };
  if (idx === 1) {
    const theta = -Math.PI / 2 + u * (Math.PI / 2);
    return {
      e: L + R * Math.cos(theta),
      n: R + R * Math.sin(theta),
      h: theta + Math.PI / 2,
      curv: 1 / R,
    };
  }
  if (idx === 2) return { e: L + R, n: R + remain, h: Math.PI / 2, curv: 0 };
  if (idx === 3) {
    const theta = u * (Math.PI / 2);
    return {
      e: L + R * Math.cos(theta),
      n: R + W + R * Math.sin(theta),
      h: theta + Math.PI / 2,
      curv: 1 / R,
    };
  }
  if (idx === 4) return { e: L - remain, n: W + 2 * R, h: Math.PI, curv: 0 };
  if (idx === 5) {
    const theta = Math.PI / 2 + u * (Math.PI / 2);
    return {
      e: R * Math.cos(theta),
      n: R + W + R * Math.sin(theta),
      h: theta + Math.PI / 2,
      curv: 1 / R,
    };
  }
  if (idx === 6) return { e: -R, n: R + W - remain, h: -Math.PI / 2, curv: 0 };
  const theta = Math.PI + u * (Math.PI / 2);
  return {
    e: R * Math.cos(theta),
    n: R + R * Math.sin(theta),
    h: theta + Math.PI / 2,
    curv: 1 / R,
  };
}

/** Distance, speed, and tangential accel for a start-and-stop lap. */
export function alongTrack(t, T, perimeter) {
  const Vpeak = (2 * perimeter) / T;
  const v = Vpeak * Math.sin((Math.PI * t) / T) ** 2;
  const s = Vpeak * (t / 2 - (T * Math.sin((2 * Math.PI * t) / T)) / (4 * Math.PI));
  const aT = Vpeak * Math.sin((2 * Math.PI * t) / T) * (Math.PI / T);
  return { s: Math.min(Math.max(s, 0), perimeter), v, aT };
}

export function worldState(tMotion, T, route = ROUTE) {
  const P = routePerimeter(route);
  const { s, v, aT } = alongTrack(tMotion, T, P);
  const fr = routeFrame(s, route);
  const h = fr.h;
  const k = fr.curv;
  const ae = aT * Math.cos(h) - k * v * v * Math.sin(h);
  const an = aT * Math.sin(h) + k * v * v * Math.cos(h);
  const hill = 1.5;
  const w = (2 * Math.PI) / P;
  const up = hill * Math.sin(w * s);
  const vu = hill * Math.cos(w * s) * w * v;
  const au = hill * w * (-Math.sin(w * s) * w * v * v + Math.cos(w * s) * aT);
  return {
    e: fr.e,
    n: fr.n,
    up,
    ve: v * Math.cos(h),
    vn: v * Math.sin(h),
    vu,
    ae,
    an,
    au,
    h,
    s,
    curv: k,
    speed: v,
  };
}

function courseClockwise(hRad) {
  let course = 90 - (hRad * 180) / Math.PI;
  course %= 360;
  if (course < 0) course += 360;
  return course;
}

function makeRng(seed) {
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

const ZERO = {
  e: 0, n: 0, up: 0, ve: 0, vn: 0, vu: 0, ae: 0, an: 0, au: 0, h: 0, s: 0, curv: 0, speed: 0,
};

/**
 * @param {object} [options]
 * @param {number} [options.dt] sample period, seconds
 * @param {number} [options.seed]
 * @param {number} [options.noise] 0 = clean sensors, 1 = default phone-like noise
 * @param {'both'|'linear'|'raw-ios'|'raw-specific'} [options.channels]
 * @param {number} [options.T] moving duration
 * @param {number[]} [options.deviceBias] device-frame accel bias, m/s²
 */
export function generateDemo(options = {}) {
  const dt = options.dt ?? 0.02;
  const seed = options.seed ?? 7;
  const noise = options.noise ?? 1;
  const channels = options.channels ?? "both";
  const T = options.T ?? 40;
  const cal = options.calibrationHold ?? 1.5;
  const endHold = options.endHold ?? 1.2;
  const deviceBias = options.deviceBias ?? [0.02, -0.012, 0.01];
  const route = ROUTE;
  const P = routePerimeter(route);
  const origin = options.origin ?? { lat: 37.4, lon: -122.08, alt: 18 };
  const rng = makeRng(seed);
  const beta = 76;
  const gamma = 6;
  const motion = [];
  const truth = [];
  const total = cal + T + endHold;

  for (let t = 0; t <= total + 1e-9; t += dt) {
    let st;
    if (t < cal) st = ZERO;
    else if (t > cal + T) st = { ...ZERO, h: 0 };
    else st = worldState(t - cal, T, route);

    const course = courseClockwise(st.h);
    const alpha = (360 - course) % 360;
    const yawRate = st.curv * st.speed * (180 / Math.PI);
    const nA = noise * 0.02;
    const nG = noise * 0.35;
    const nAng = noise * 0.25;
    const ori = [
      alpha + gauss(rng) * nAng,
      beta + gauss(rng) * nAng,
      gamma + gauss(rng) * nAng * 0.5,
    ];
    const R = deviceToEnu(ori[0], ori[1], ori[2]);
    const RT = transpose(R);
    const aWorld = [
      st.ae + gauss(rng) * nA,
      st.an + gauss(rng) * nA,
      st.au + gauss(rng) * nA,
    ];
    // Rotate the clean-plus-noise world accel into the device, then add bias.
    // Orientation noise makes this slightly inconsistent, like a real phone.
    const aDev = add(mulMatVec(RT, aWorld), deviceBias);
    const upDev = mulMatVec(RT, [0, 0, 1]);
    const sample = {
      t,
      gyro: [yawRate + gauss(rng) * nG, gauss(rng) * nG, gauss(rng) * nG],
      ori,
    };
    // iOS reports both acceleration channels negated relative to the W3C
    // device frame: including-gravity at rest is −g along Up, and a push
    // toward the top of the phone is −y. Android/specific force is +g along Up.
    const ios = channels !== "raw-specific" && channels !== "linear";
    const reported = ios ? aDev.map((v) => -v) : aDev.slice();
    if (channels === "both" || channels === "linear" || channels === "raw-ios") {
      if (channels !== "raw-ios") sample.lin = reported.slice();
    }
    if (channels === "both" || channels === "raw-ios") {
      sample.raw = reported.map((v, i) => v - G0 * upDev[i]);
    } else if (channels === "raw-specific") {
      sample.raw = add(aDev, upDev.map((c) => c * G0));
    }
    motion.push(sample);
    truth.push({
      t,
      east: st.e,
      north: st.n,
      up: st.up,
      ve: st.ve,
      vn: st.vn,
      vu: st.vu,
    });
  }

  const gps = [];
  const gpsSigma = (options.gpsSigma ?? 2.0) * (noise === 0 ? 0 : 1);
  const accuracy = options.gpsAccuracy ?? 5;
  for (let t = 0.4; t <= total; t += 1) {
    const sample = truth[Math.round(t / dt)] ?? truth[truth.length - 1];
    const ll = enuToLatLonAlt(
      sample.east + gauss(rng) * gpsSigma,
      sample.north + gauss(rng) * gpsSigma,
      sample.up + gauss(rng) * gpsSigma * 1.4,
      origin,
    );
    const speed = Math.hypot(sample.ve, sample.vn);
    const course = courseClockwise(Math.atan2(sample.vn, sample.ve));
    gps.push({
      t,
      lat: ll.lat,
      lon: ll.lon,
      alt: ll.alt,
      speed: Math.max(0, speed + gauss(rng) * 0.12 * noise),
      heading: speed > 0.4 ? course : course,
      accuracy,
      altitudeAccuracy: Math.max(8, accuracy * 1.6),
    });
  }

  return {
    motion,
    gps,
    truth,
    origin,
    perimeter: P,
    duration: total,
    label: "Simulated rounded-rectangle walk",
  };
}
