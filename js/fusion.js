/**
 * IMU + GPS fusion in a local East / North / Up frame.
 *
 * iOS Safari conventions this code is built around (see README):
 * - DeviceMotion acceleration is in m/s² on modern iOS. Older or non-iOS
 *   WebViews sometimes report g; the magnitude of accelerationIncludingGravity
 *   is checked and scaled when it sits near 1 instead of near 9.8.
 * - Device axes: +x right, +y toward the top of the screen, +z out of the screen.
 * - iOS Safari reports BOTH `acceleration` and `accelerationIncludingGravity`
 *   with the opposite sign from the W3C / Android device frame. Flat, screen
 *   up, Android's including-gravity z is about +9.8 (specific force). iOS is
 *   about −9.8, and a push toward the top of the phone is reported as −y
 *   rather than +y. The still window compares including-gravity with Up from
 *   orientation. When that dot product is negative, both channels are multiplied
 *   by −1 into the W3C frame and gravity is then removed as a specific force.
 *   Using `acceleration` raw, without that flip, mirrors every world axis.
 * - `webkitCompassHeading` is degrees clockwise from magnetic north. W3C alpha
 *   is degrees counter-clockwise from north. Callers should pass
 *   (360 - webkitCompassHeading) mod 360.
 * - Orientation is the platform attitude (alpha, beta, gamma). Gyro is logged
 *   and used as a quality signal; it is not integrated. iOS already fuses
 *   gyro + accel + magnetometer into those angles.
 *
 * The filter is a per-axis Kalman filter. Acceleration is the control input.
 * GPS position (and speed/heading when the fix is good) is the measurement.
 * Phone GPS is several meters noisy, so quick motion inside that noise stays
 * on the IMU. Over hundreds of meters the GPS measurements pull out IMU drift.
 * When a fix is rejected or missing, the track is IMU-only. While a short
 * window of acceleration and rotation says the phone is still, a zero-velocity
 * update holds the Kalman velocity and a slow bias update follows the
 * accelerometer. There is no end-of-run correction.
 */

export const G0 = 9.80665;

/** Time after Start whose samples are thrown away (the tap and the hand settling). */
export const SETTLE_SECONDS = 1.0;
/** Still window fused as accelerometer bias. The logger shows this same interval. */
export const CALIBRATION_SECONDS = 1.5;
/** How many times a moving calibration window is thrown out before we log anyway. */
export const MAX_CAL_RESTARTS = 3;
/** Same numbers calibrate() uses to decide the phone was still. */
export const STATIONARY_LIMITS = {
  maxSpread: 0.4,
  maxGyroDps: 18,
  maxMean: 0.8,
  minSamples: 5,
};
const EARTH_A = 6378137;

export function deviceToEnu(alphaDeg, betaDeg, gammaDeg) {
  const d = Math.PI / 180;
  const a = (alphaDeg || 0) * d;
  const b = (betaDeg || 0) * d;
  const g = (gammaDeg || 0) * d;
  const cA = Math.cos(a);
  const sA = Math.sin(a);
  const cB = Math.cos(b);
  const sB = Math.sin(b);
  const cG = Math.cos(g);
  const sG = Math.sin(g);
  // Device vector → ENU. Columns are the device axes expressed in ENU.
  return [
    [cA * cG - sA * sB * sG, -sA * cB, cA * sG + sA * sB * cG],
    [sA * cG + cA * sB * sG, cA * cB, sA * sG - cA * sB * cG],
    [-cB * sG, sB, cB * cG],
  ];
}

export function transpose(m) {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

export function mulMatVec(m, v) {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

export function dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function sub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function add(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function scale(a, s) {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function norm(a) {
  return Math.hypot(a[0], a[1], a[2]);
}

export function latLonAltToEnu(lat, lon, alt, origin) {
  const lat0 = (origin.lat * Math.PI) / 180;
  const dLat = ((lat - origin.lat) * Math.PI) / 180;
  const dLon = ((lon - origin.lon) * Math.PI) / 180;
  const east = dLon * Math.cos(lat0) * EARTH_A;
  const north = dLat * EARTH_A;
  const up = (alt ?? origin.alt ?? 0) - (origin.alt ?? 0);
  return [east, north, up];
}

export function enuToLatLonAlt(east, north, up, origin) {
  const lat0 = (origin.lat * Math.PI) / 180;
  const dLat = north / EARTH_A;
  const dLon = east / (EARTH_A * Math.cos(lat0));
  return {
    lat: origin.lat + (dLat * 180) / Math.PI,
    lon: origin.lon + (dLon * 180) / Math.PI,
    alt: (origin.alt ?? 0) + up,
  };
}

/**
 * 2-state Kalman filter: position and velocity, acceleration as a control input.
 * Exported so the covariance update can be checked directly.
 */
export class AxisKF {
  constructor(p0 = 0, v0 = 0, pVar = 0.25, vVar = 0.25) {
    this.p = p0;
    this.v = v0;
    this.Ppp = pVar;
    this.Ppv = 0;
    this.Pvv = vVar;
  }

  predict(a, dt, sigmaA) {
    const dt2 = dt * dt;
    const p = this.p + this.v * dt + 0.5 * a * dt2;
    const v = this.v + a * dt;
    const Ppp = this.Ppp + 2 * dt * this.Ppv + dt2 * this.Pvv;
    const Ppv = this.Ppv + dt * this.Pvv;
    const Pvv = this.Pvv;
    const q = sigmaA * sigmaA;
    this.p = p;
    this.v = v;
    this.Ppp = Ppp + q * dt2 * dt2 * 0.25;
    this.Ppv = Ppv + q * dt2 * dt * 0.5;
    this.Pvv = Pvv + q * dt2;
  }

  /** Position measurement. Joseph form keeps the covariance positive. */
  updatePos(z, sigma) {
    const r = sigma * sigma;
    const y = z - this.p;
    const s = this.Ppp + r;
    if (!(s > 0)) return;
    const k0 = this.Ppp / s;
    const k1 = this.Ppv / s;
    const p = this.p + k0 * y;
    const v = this.v + k1 * y;
    const i00 = 1 - k0;
    const MP00 = i00 * this.Ppp;
    const MP01 = i00 * this.Ppv;
    const MP10 = -k1 * this.Ppp + this.Ppv;
    const MP11 = -k1 * this.Ppv + this.Pvv;
    this.p = p;
    this.v = v;
    this.Ppp = Math.max(MP00 * i00 + k0 * r * k0, 1e-9);
    this.Ppv = MP00 * -k1 + MP01 + k0 * r * k1;
    this.Pvv = Math.max(MP10 * -k1 + MP11 + k1 * r * k1, 1e-9);
  }

  /** Velocity measurement (GPS speed or a zero-speed update). */
  updateVel(z, sigma) {
    const r = sigma * sigma;
    const y = z - this.v;
    const s = this.Pvv + r;
    if (!(s > 0)) return;
    const k0 = this.Ppv / s;
    const k1 = this.Pvv / s;
    const p = this.p + k0 * y;
    const v = this.v + k1 * y;
    const i11 = 1 - k1;
    const MP00 = this.Ppp - k0 * this.Ppv;
    const MP01 = this.Ppv - k0 * this.Pvv;
    const MP10 = i11 * this.Ppv;
    const MP11 = i11 * this.Pvv;
    this.p = p;
    this.v = v;
    this.Ppp = Math.max(MP00 + MP01 * -k0 + k0 * r * k0, 1e-9);
    this.Ppv = MP01 * i11 + k0 * r * k1;
    this.Pvv = Math.max(MP10 * -k0 + MP11 * i11 + k1 * r * k1, 1e-9);
  }
}

function finite(n) {
  return typeof n === "number" && Number.isFinite(n);
}

function vec3(x, y, z) {
  if (!finite(x) || !finite(y) || !finite(z)) return null;
  return [x, y, z];
}

function normalizeSample(s) {
  const lin = s.lin
    ? vec3(s.lin[0], s.lin[1], s.lin[2])
    : vec3(s.ax, s.ay, s.az);
  const raw = s.raw
    ? vec3(s.raw[0], s.raw[1], s.raw[2])
    : vec3(s.agx, s.agy, s.agz);
  const gyroSrc = s.gyro || s.gyroDps;
  const gyro = gyroSrc
    ? vec3(gyroSrc[0], gyroSrc[1], gyroSrc[2])
    : vec3(s.ra, s.rb, s.rg);
  let ori = null;
  const oriSrc = s.ori || s.orientationDeg;
  if (oriSrc && finite(oriSrc[0]) && finite(oriSrc[1]) && finite(oriSrc[2])) {
    ori = [oriSrc[0], oriSrc[1], oriSrc[2]];
  } else if (finite(s.alpha) && finite(s.beta) && finite(s.gamma)) {
    ori = [s.alpha, s.beta, s.gamma];
  }
  return { t: s.t, lin, raw, gyro, ori };
}

function median(values) {
  if (!values.length) return NaN;
  const a = values.slice().sort((x, y) => x - y);
  const m = Math.floor(a.length / 2);
  return a.length % 2 ? a[m] : 0.5 * (a[m - 1] + a[m]);
}

function mean(list) {
  const s = [0, 0, 0];
  for (const v of list) {
    s[0] += v[0];
    s[1] += v[1];
    s[2] += v[2];
  }
  const n = list.length || 1;
  return [s[0] / n, s[1] / n, s[2] / n];
}

function stdComponent(list, axis) {
  if (list.length < 2) return 0;
  let m = 0;
  for (const v of list) m += v[axis];
  m /= list.length;
  let s = 0;
  for (const v of list) {
    const d = v[axis] - m;
    s += d * d;
  }
  return Math.sqrt(s / list.length);
}

function detectScale(samples) {
  const mags = [];
  for (const s of samples) {
    if (s.raw) mags.push(norm(s.raw));
    else if (s.lin && norm(s.lin) > 4) mags.push(norm(s.lin));
    if (mags.length >= 80) break;
  }
  const med = median(mags);
  if (med > 0.55 && med < 2.2) return G0;
  return 1;
}

function applyScale(samples, factor) {
  if (factor === 1) return;
  for (const s of samples) {
    if (s.lin) s.lin = scale(s.lin, factor);
    if (s.raw) s.raw = scale(s.raw, factor);
  }
}

function orientationOf(sample) {
  if (!sample.ori) return deviceToEnu(0, 0, 0);
  return deviceToEnu(sample.ori[0], sample.ori[1], sample.ori[2]);
}

/**
 * Kinematic acceleration in the device frame (gravity removed), before bias.
 * `convention` is 'gravity' (iOS: raw includes the gravity vector) or
 * 'specific' (raw is specific force, +g when the axis points up).
 */
export function kinematicDevice(sample, R, convention, g = G0, frameSign = 1) {
  const up = mulMatVec(transpose(R), [0, 0, 1]);
  const sign = frameSign === -1 ? -1 : 1;
  if (sample.lin) return scale(sample.lin, sign);
  if (!sample.raw) return null;
  return sub(scale(sample.raw, sign), scale(up, g));
}

/**
 * Stationarity of an already-scaled sample window. This is the check the
 * logger uses live, and the check calibrate() uses on the recorded window.
 */
function measureStill(samples, g) {
  const lins = [];
  const gyros = [];
  let oriCount = 0;
  // Per-sample dots, not dot(mean(raw), mean(up)). A phone that turns or flips
  // while otherwise still keeps raw aligned with that sample's Up, but the
  // averaged vectors cancel and the sign check used to fail.
  let alignSum = 0;
  let alignN = 0;
  for (const s of samples) {
    const R = orientationOf(s);
    if (s.ori) oriCount++;
    if (s.raw) {
      const up = mulMatVec(transpose(R), [0, 0, 1]);
      alignSum += dot(s.raw, up);
      alignN++;
    }
    if (s.lin) lins.push(s.lin);
    if (s.gyro) gyros.push(norm(s.gyro));
  }
  let convention = "gravity";
  let guessed = true;
  let signKnown = false;
  if (alignN) {
    const alignment = alignSum / alignN;
    if (alignment <= -3) {
      convention = "gravity";
      guessed = false;
      signKnown = true;
    } else if (alignment >= 3) {
      convention = "specific";
      guessed = false;
      signKnown = true;
    }
  }
  // Confirmed iOS (including-gravity points with gravity) means the linear
  // channel is negated too. A mere default of 'gravity' with no raw vector
  // must not flip a W3C linear acceleration.
  const frameSign = signKnown && convention === "gravity" ? -1 : 1;
  let linIncludesGravity = false;
  if (lins.length) {
    const linMag = norm(mean(lins));
    if (linMag > 6 && linMag < 14) linIncludesGravity = true;
  }
  if (lins.length && !linIncludesGravity) guessed = false;

  const kinSamples = [];
  for (const s of samples) {
    const R = orientationOf(s);
    const src = linIncludesGravity ? { ...s, lin: null } : s;
    const k = kinematicDevice(src, R, convention, g, frameSign);
    if (k) kinSamples.push(k);
  }
  const gyroMean = gyros.length ? gyros.reduce((a, b) => a + b, 0) / gyros.length : 0;
  const spread = kinSamples.length
    ? Math.max(stdComponent(kinSamples, 0), stdComponent(kinSamples, 1), stdComponent(kinSamples, 2))
    : Infinity;
  const meanKin = kinSamples.length ? mean(kinSamples) : [0, 0, 0];
  const meanNorm = norm(meanKin);
  const ready = kinSamples.length >= STATIONARY_LIMITS.minSamples;
  const within =
    spread < STATIONARY_LIMITS.maxSpread &&
    gyroMean < STATIONARY_LIMITS.maxGyroDps &&
    meanNorm < STATIONARY_LIMITS.maxMean;
  const stationary = ready && within;
  const exceeds =
    ready &&
    (spread >= STATIONARY_LIMITS.maxSpread ||
      gyroMean >= STATIONARY_LIMITS.maxGyroDps ||
      meanNorm >= STATIONARY_LIMITS.maxMean);
  const bias = stationary ? meanKin.slice() : [0, 0, 0];
  for (let i = 0; i < 3; i++) bias[i] = Math.max(-1.5, Math.min(1.5, bias[i]));
  return {
    stationary,
    exceeds,
    ready,
    spread,
    gyroMean,
    meanNorm,
    meanKin,
    bias,
    convention,
    guessed: guessed || oriCount < samples.length * 0.5,
    signKnown,
    frameSign,
    linIncludesGravity,
    oriCount,
    sampleCount: samples.length,
  };
}

function calibrate(samples, seconds, g) {
  const t0 = samples[0].t;
  const signProbe = samples.filter((s) => s.t <= t0 + Math.max(seconds, 1.5));
  const probed = measureStill(signProbe.length ? signProbe : samples.slice(0, 8), g);
  if (!(seconds > 0)) {
    return {
      bias: [0, 0, 0],
      convention: probed.convention,
      guessed: probed.guessed,
      signKnown: probed.signKnown,
      frameSign: probed.frameSign,
      stationary: false,
      seconds: 0,
      linIncludesGravity: probed.linIncludesGravity,
      oriCount: probed.oriCount,
      skipped: true,
    };
  }
  const window = samples.filter((s) => s.t <= t0 + seconds);
  const used = window.length >= 5 ? window : samples.slice(0, Math.min(samples.length, 8));
  const measured = measureStill(used, g);
  return {
    bias: measured.bias,
    convention: measured.convention,
    guessed: measured.guessed,
    signKnown: measured.signKnown,
    frameSign: measured.frameSign,
    stationary: measured.stationary,
    seconds: used.length ? used[used.length - 1].t - used[0].t : 0,
    linIncludesGravity: measured.linIncludesGravity,
    oriCount: measured.oriCount,
    skipped: false,
  };
}

/**
 * Live calibration check. Scales g-vs-m/s² the same way computeTrack does,
 * then applies STATIONARY_LIMITS. `exceeds` is the "movement detected" signal.
 */
export function assessStationary(samples, g = G0) {
  const normed = (samples || []).map(normalizeSample).filter((s) => finite(s.t));
  if (!normed.length) {
    return {
      stationary: false,
      exceeds: false,
      ready: false,
      spread: Infinity,
      gyroMean: 0,
      meanNorm: 0,
      sampleCount: 0,
    };
  }
  const sensorScale = detectScale(normed);
  applyScale(normed, sensorScale);
  return measureStill(normed, g);
}

function spread(arr, from, to, delta) {
  if (!arr.length || !Number.isFinite(delta) || delta === 0) return;
  const end = Math.min(to, arr.length - 1);
  const start = Math.max(0, Math.min(from, end));
  const n = end - start;
  if (n <= 0) {
    arr[end] += delta;
    return;
  }
  for (let i = start; i <= end; i++) {
    arr[i] += ((i - start) / n) * delta;
  }
}

function emptyTrack() {
  return {
    t: [],
    east: [],
    north: [],
    up: [],
    ve: [],
    vn: [],
    vu: [],
    ae: [],
    an: [],
    au: [],
    specificG: [],
  };
}

/**
 * @param {Array} motion samples with t (s) and lin/raw/gyro/ori
 * @param {Array} gps samples with t, lat, lon, alt, speed, heading, accuracy, altitudeAccuracy
 * @param {object} [options]
 */
function computeGpsTrack(gps) {
  const fixes = (gps || [])
    .filter((p) => finite(p.t) && finite(p.lat) && finite(p.lon))
    .map((p) => ({ ...p }))
    .sort((a, b) => a.t - b.t);
  if (fixes.length < 2) {
    return {
      ...emptyTrack(),
      mode: "gps",
      sensorMode: "gps",
      caveats: ["GPS only needs at least two fixes before it can draw a path."],
      calibration: null,
      calibrationSkipped: false,
      origin: null,
      gpsUsed: fixes.length,
      gpsRejected: 0,
      gaps: 0,
      spikes: 0,
      detrended: null,
      horizontalSigma: NaN,
      summary: summarizeEmpty(),
    };
  }
  const origin = {
    lat: fixes[0].lat,
    lon: fixes[0].lon,
    alt: finite(fixes[0].alt) ? fixes[0].alt : 0,
  };
  const t0 = fixes[0].t;
  const out = emptyTrack();
  for (const fix of fixes) {
    const enu = latLonAltToEnu(fix.lat, fix.lon, finite(fix.alt) ? fix.alt : origin.alt, origin);
    out.t.push(fix.t - t0);
    out.east.push(enu[0]);
    out.north.push(enu[1]);
    out.up.push(enu[2]);
    if (finite(fix.speed) && finite(fix.heading)) {
      const h = (fix.heading * Math.PI) / 180;
      out.ve.push(fix.speed * Math.sin(h));
      out.vn.push(fix.speed * Math.cos(h));
    } else {
      out.ve.push(NaN);
      out.vn.push(NaN);
    }
    out.vu.push(NaN);
    out.specificG.push(NaN);
  }
  for (let i = 0; i < out.t.length; i++) {
    if (!finite(out.ve[i]) || !finite(out.vn[i])) {
      if (i === 0) {
        out.ve[i] = 0;
        out.vn[i] = 0;
        out.vu[i] = 0;
      } else {
        const dt = out.t[i] - out.t[i - 1] || 1e-3;
        out.ve[i] = (out.east[i] - out.east[i - 1]) / dt;
        out.vn[i] = (out.north[i] - out.north[i - 1]) / dt;
        out.vu[i] = (out.up[i] - out.up[i - 1]) / dt;
      }
    } else {
      const dt = i === 0 ? 1 : out.t[i] - out.t[i - 1] || 1e-3;
      out.vu[i] = i === 0 ? 0 : (out.up[i] - out.up[i - 1]) / dt;
    }
  }
  out.ae.push(0);
  out.an.push(0);
  out.au.push(0);
  for (let i = 1; i < out.t.length; i++) {
    const dt = out.t[i] - out.t[i - 1] || 1e-3;
    out.ae.push((out.ve[i] - out.ve[i - 1]) / dt);
    out.an.push((out.vn[i] - out.vn[i - 1]) / dt);
    out.au.push((out.vu[i] - out.vu[i - 1]) / dt);
  }
  const accuracies = fixes.map((f) => f.accuracy).filter((a) => finite(a));
  return {
    ...out,
    mode: "gps",
    sensorMode: "gps",
    caveats: [
      "GPS only. Position and velocity come from satellite fixes. Acceleration is the change in that GPS velocity, not the accelerometer, and it is much noisier.",
    ],
    calibration: null,
    calibrationSkipped: false,
    origin,
    gpsUsed: fixes.length,
    gpsRejected: 0,
    gaps: 0,
    spikes: 0,
    detrended: null,
    horizontalSigma: accuracies.length ? median(accuracies) : NaN,
    summary: summarize(out, { gpsUsed: fixes.length, gpsCount: fixes.length, imuCount: 0 }),
  };
}

export function computeTrack(motion, gps = [], options = {}) {
  const sensorMode = options.sensorMode || "fused";
  if (sensorMode === "gps") return computeGpsTrack(gps, options);
  const gapSeconds = options.gapSeconds ?? 0.25;
  const calibrationSeconds = options.calibrationSkipped ? 0 : (options.calibrationSeconds ?? CALIBRATION_SECONDS);
  const g = options.g ?? G0;
  const samples = (motion || []).map(normalizeSample).filter((s) => finite(s.t));
  samples.sort((a, b) => a.t - b.t);
  if (!samples.length) {
    return {
      ...emptyTrack(),
      mode: "imu-only",
      caveats: ["No motion samples were recorded."],
      calibration: null,
      origin: null,
      gpsUsed: 0,
      gpsRejected: 0,
      gaps: 0,
      spikes: 0,
      detrended: null,
      horizontalSigma: NaN,
      summary: summarizeEmpty(),
    };
  }

  const sensorScale = detectScale(samples);
  applyScale(samples, sensorScale);
  const cal = calibrate(samples, calibrationSeconds, g);

  const gpsList = sensorMode === "motion"
    ? []
    : (gps || [])
        .filter((p) => finite(p.t) && finite(p.lat) && finite(p.lon))
        .map((p) => ({ ...p }))
        .sort((a, b) => a.t - b.t);

  const bias = (cal.bias || [0, 0, 0]).slice();
  const zuptOn = options.zupt !== false && sensorMode !== "gps";
  // Confirmed only after this much of the future window stays still. The
  // uncommitted tail is the rollback: a step never enters the bias update,
  // and those samples are integrated instead of being zeroed.
  const ZUPT_WINDOW = 0.45;

  const kfE = new AxisKF();
  const kfN = new AxisKF();
  const kfU = new AxisKF();
  const out = emptyTrack();
  let lastT = null;
  let origin = null;
  let anchor = [0, 0, 0];
  let lastGpsIndex = 0;
  let gpsUsed = 0;
  let gpsRejected = 0;
  let gpsHeld = 0;
  let gaps = 0;
  let spikes = 0;
  let seenOrientation = false;
  const accuracies = [];
  let verticalGps = false;
  let lastGpsTime = null;
  let stillTime = 0;
  let motionTime = 0;
  let gqi = 0;

  const push = (t, aW, specific) => {
    out.t.push(t);
    out.east.push(kfE.p);
    out.north.push(kfN.p);
    out.up.push(kfU.p);
    out.ve.push(kfE.v);
    out.vn.push(kfN.v);
    out.vu.push(kfU.v);
    out.ae.push(aW[0]);
    out.an.push(aW[1]);
    out.au.push(aW[2]);
    out.specificG.push(specific);
  };

  const looksStill = (buf, minSpan) => {
    if (buf.length < 5) return false;
    const span = buf[buf.length - 1].t - buf[0].t;
    if (span < minSpan) return false;
    let mx = 0;
    let my = 0;
    let mz = 0;
    let gx = 0;
    const n = buf.length;
    for (const s of buf) {
      mx += s.kin[0] - bias[0];
      my += s.kin[1] - bias[1];
      mz += s.kin[2] - bias[2];
      gx += s.gyro;
    }
    mx /= n;
    my /= n;
    mz /= n;
    gx /= n;
    let sx = 0;
    let sy = 0;
    let sz = 0;
    for (const s of buf) {
      sx += (s.kin[0] - bias[0] - mx) ** 2;
      sy += (s.kin[1] - bias[1] - my) ** 2;
      sz += (s.kin[2] - bias[2] - mz) ** 2;
    }
    const spread = Math.sqrt(Math.max(sx, sy, sz) / n);
    const meanN = Math.hypot(mx, my, mz);
    return spread < 0.25 && gx < STATIONARY_LIMITS.maxGyroDps && meanN < 0.3;
  };

  const fixIsMoving = (fix, prev) => {
    const speedAcc = finite(fix.speedAccuracy) ? fix.speedAccuracy : 0.25;
    if (finite(fix.speed) && fix.speed > Math.max(0.5, 2 * speedAcc)) return true;
    if (!prev) return false;
    const step = latLonAltToEnu(fix.lat, fix.lon, 0, { lat: prev.lat, lon: prev.lon, alt: 0 });
    const acc = Math.max(
      finite(fix.accuracy) ? fix.accuracy : 0,
      finite(prev.accuracy) ? prev.accuracy : 0,
    );
    return Math.hypot(step[0], step[1]) > Math.max(6, 2.5 * acc);
  };

  // GPS is about 1 Hz, so a fix just after this sample still describes it.
  // Any fix in that window that says "moving" vetoes the zero-velocity update.
  const gpsMoving = (t) => {
    const horizon = 1.25;
    let prev = null;
    for (const fix of gpsList) {
      if (fix.t < t - horizon) {
        prev = fix;
        continue;
      }
      if (fix.t > t + horizon) break;
      if (fixIsMoving(fix, prev)) return true;
      prev = fix;
    }
    return false;
  };

  const applyGpsFix = (fix, imuStill) => {
    const acc = finite(fix.accuracy) ? fix.accuracy : 30;
    if (acc > 80) {
      gpsRejected++;
      return;
    }
    const moving = gpsMoving(fix.t);
    if (!origin) {
      origin = {
        lat: fix.lat,
        lon: fix.lon,
        alt: finite(fix.alt) ? fix.alt : 0,
      };
      anchor = [kfE.p, kfN.p, kfU.p];
      lastGpsIndex = Math.max(0, out.t.length - 1);
      lastGpsTime = fix.t;
      gpsUsed++;
      accuracies.push(acc);
      return;
    }
    const enu = latLonAltToEnu(
      fix.lat,
      fix.lon,
      finite(fix.alt) ? fix.alt : origin.alt,
      origin,
    );
    const zE = anchor[0] + enu[0];
    const zN = anchor[1] + enu[1];
    const zU = anchor[2] + enu[2];
    const jump = Math.hypot(zE - kfE.p, zN - kfN.p);
    const dtGps = lastGpsTime == null ? 1 : Math.max(0.2, fix.t - lastGpsTime);
    const allow = Math.max(80, acc * 6) + Math.hypot(kfE.v, kfN.v) * dtGps + 30 * dtGps;
    if (jump > allow) {
      gpsRejected++;
      return;
    }
    if (imuStill && !moving) {
      gpsHeld++;
      gpsUsed++;
      accuracies.push(acc);
      lastGpsTime = fix.t;
      return;
    }
    const before = { pe: kfE.p, pn: kfN.p, pu: kfU.p, ve: kfE.v, vn: kfN.v, vu: kfU.v };
    const sigmaH = Math.max(acc, 4);
    kfE.updatePos(zE, sigmaH);
    kfN.updatePos(zN, sigmaH);
    if (finite(fix.alt) && finite(fix.altitudeAccuracy) && fix.altitudeAccuracy < 8) {
      kfU.updatePos(zU, Math.max(fix.altitudeAccuracy, 3));
      verticalGps = true;
    }
    const speed = finite(fix.speed) ? fix.speed : null;
    if (speed != null && acc < 20) {
      if (speed < 0.35) {
        kfE.updateVel(0, 0.15);
        kfN.updateVel(0, 0.15);
        kfU.updateVel(0, 0.3);
      } else if (speed > 0.5 && finite(fix.heading)) {
        const h = (fix.heading * Math.PI) / 180;
        const sigmaV = Math.max(0.45, acc * 0.12);
        kfE.updateVel(speed * Math.sin(h), sigmaV);
        kfN.updateVel(speed * Math.cos(h), sigmaV);
      }
    }
    const idx = out.t.length - 1;
    if (idx >= 0) {
      spread(out.east, lastGpsIndex, idx, kfE.p - before.pe);
      spread(out.north, lastGpsIndex, idx, kfN.p - before.pn);
      spread(out.up, lastGpsIndex, idx, kfU.p - before.pu);
      spread(out.ve, lastGpsIndex, idx, kfE.v - before.ve);
      spread(out.vn, lastGpsIndex, idx, kfN.v - before.vn);
      spread(out.vu, lastGpsIndex, idx, kfU.v - before.vu);
      kfE.p = out.east[idx];
      kfN.p = out.north[idx];
      kfU.p = out.up[idx];
      kfE.v = out.ve[idx];
      kfN.v = out.vn[idx];
      kfU.v = out.vu[idx];
      lastGpsIndex = idx;
    }
    lastGpsTime = fix.t;
    gpsUsed++;
    accuracies.push(acc);
  };

  const applyGpsUpTo = (t, imuStill) => {
    while (gqi < gpsList.length && gpsList[gqi].t <= t + 1e-9) {
      applyGpsFix(gpsList[gqi], imuStill);
      gqi++;
    }
  };

  const commitSample = (item, windowStill) => {
    const applyZupt = zuptOn && windowStill;
    const s = item.s;
    if (lastT == null) {
      lastT = s.t;
      if (s.ori) seenOrientation = true;
      push(s.t, [0, 0, 0], specificForceG(s, sensorScale, g));
      applyGpsUpTo(s.t, false);
      return;
    }
    const dt = s.t - lastT;
    if (!(dt > 0)) return;
    if (s.ori) seenOrientation = true;
    motionTime += dt;
    if (dt > gapSeconds) {
      gaps++;
      kfE.Ppp += 25;
      kfN.Ppp += 25;
      kfU.Ppp += 36;
      lastT = s.t;
      push(s.t, [0, 0, 0], specificForceG(s, sensorScale, g));
      applyGpsUpTo(s.t, false);
      return;
    }
    let aW = [0, 0, 0];
    if (item.kin) {
      const aD = sub(item.kin, bias);
      aW = mulMatVec(item.R, aD);
      if (norm(aW) > 60) {
        aW = [0, 0, 0];
        spikes++;
      }
    }
    const spin = item.gyro > 80 ? 2.2 : item.gyro > 35 ? 1.5 : 1;
    kfE.predict(aW[0], dt, 0.55 * spin);
    kfN.predict(aW[1], dt, 0.55 * spin);
    kfU.predict(aW[2], dt, 1.3 * spin);
    if (windowStill) stillTime += dt;
    if (applyZupt) {
      // Velocity measurement only. The cross-covariance would otherwise rewind
      // position when a real stop brings a large speed down to zero.
      kfE.Ppv = 0;
      kfN.Ppv = 0;
      kfU.Ppv = 0;
      kfE.updateVel(0, 0.05);
      kfN.updateVel(0, 0.05);
      kfU.updateVel(0, 0.05);
      if (item.kin) {
        const alpha = 1 - Math.exp(-dt / 8);
        bias[0] += alpha * (item.kin[0] - bias[0]);
        bias[1] += alpha * (item.kin[1] - bias[1]);
        bias[2] += alpha * (item.kin[2] - bias[2]);
      }
    }
    lastT = s.t;
    push(s.t, aW, specificForceG(s, sensorScale, g));
    applyGpsUpTo(s.t, applyZupt);
  };

  const pending = [];
  const drain = (force) => {
    while (pending.length) {
      const span = pending[pending.length - 1].t - pending[0].t;
      if (!force && span < ZUPT_WINDOW) break;
      const minSpan = force ? 0.2 : ZUPT_WINDOW - 0.08;
      const windowStill = looksStill(pending, minSpan) && !gpsMoving(pending[0].t);
      commitSample(pending.shift(), windowStill);
    }
  };

  for (const s of samples) {
    const R = orientationOf(s);
    const src = cal.linIncludesGravity ? { ...s, lin: null } : s;
    const kin = kinematicDevice(src, R, cal.convention, g, cal.frameSign || 1) || [0, 0, 0];
    pending.push({ s, t: s.t, R, kin, gyro: s.gyro ? norm(s.gyro) : 0 });
    drain(false);
  }
  drain(true);
  if (gqi < gpsList.length && out.t.length) applyGpsUpTo(out.t[out.t.length - 1] + 1, false);

  const medAcc = median(accuracies);
  let mode = "imu-only";
  if (gpsUsed > 1 && medAcc <= 20) mode = "fused";
  else if (gpsUsed > 1) mode = "gps-weak";
  else if (gpsUsed === 1) mode = "imu-only";

  const caveats = [];
  if (!seenOrientation) {
    caveats.push(
      "No orientation was recorded, so acceleration stayed in the phone's own axes instead of East / North / Up.",
    );
  }
  if (cal.skipped) {
    caveats.push("Calibration was turned off, so accelerometer bias was left at zero.");
  } else if (!cal.stationary) {
    caveats.push(
      "The phone was moving when logging started, so accelerometer bias was not estimated. Drift will be worse.",
    );
  }
  if (cal.guessed && seenOrientation) {
    caveats.push(
      "The accelerometer sign could not be confirmed from a still start. This track assumes the iOS convention: accelerationIncludingGravity points the same way as gravity.",
    );
  }
  if (sensorScale !== 1) {
    caveats.push("Acceleration values looked like they were in g and were scaled to m/s².");
  }
  if (sensorMode === "motion") {
    caveats.push(
      "Motion sensors only. GPS was not fused. Position is double-integrated acceleration, and velocity is held at zero only while the phone is detected still.",
    );
  } else if (mode === "imu-only") {
    if (gpsUsed === 1) {
      caveats.push(
        "Only one GPS fix arrived. It set the local origin and did not correct drift. Position is double-integrated acceleration.",
      );
    } else {
      caveats.push(
        "No usable GPS. Position is double-integrated acceleration. That drifts quickly if any bias remains — a leftover 0.02 m/s² is about 10 m of error after 30 seconds.",
      );
    }
  } else if (mode === "gps-weak") {
    caveats.push(
      `GPS was coarse (median accuracy ${medAcc.toFixed(0)} m). The broad shape follows GPS; bends smaller than that are not trustworthy.`,
    );
  } else {
    caveats.push(
      `GPS and the IMU are fused (median accuracy ${medAcc.toFixed(0)} m). Motion inside that radius is mostly the IMU and still drifts between fixes.`,
    );
  }
  const stillFraction = motionTime > 0 ? stillTime / motionTime : 0;
  if (!zuptOn) {
    caveats.push(
      "Zero-velocity correction was off, so a drifting accelerometer bias integrates straight into position.",
    );
  } else {
    const pct = Math.round(stillFraction * 100);
    caveats.push(
      `Zero-velocity updates held the phone still for ${pct}% of the recording. A smooth coast with no GPS and little rotation is indistinguishable from sitting still and is held too.`,
    );
  }
  if (gpsHeld > 0) {
    caveats.push(
      "While the phone was still, GPS position updates were ignored so a wandering indoor fix could not drag the track.",
    );
  }
  if (!verticalGps && mode !== "imu-only") {
    caveats.push(
      "GPS altitude was missing or no better than 8 m, so height is IMU-only. It drifts faster than the horizontal path.",
    );
  }
  if (gaps) {
    caveats.push(
      `${gaps} gap${gaps === 1 ? "" : "s"} longer than ${gapSeconds} s ${gaps === 1 ? "was" : "were"} not integrated. Leaving the app or letting the screen lock drops samples.`,
    );
  }
  if (spikes) {
    caveats.push(`${spikes} acceleration spike${spikes === 1 ? "" : "s"} above 6 g ${spikes === 1 ? "was" : "were"} left out of the integration.`);
  }
  if (gpsRejected) {
    caveats.push(`${gpsRejected} GPS fix${gpsRejected === 1 ? "" : "es"} looked like an outlier and ${gpsRejected === 1 ? "was" : "were"} ignored.`);
  }

  const summary = summarize(out, {
    gpsUsed,
    gpsRejected,
    gaps,
    imuCount: samples.length,
    gpsCount: gpsList.length,
  });

  return {
    ...out,
    mode,
    caveats,
    sensorMode: options.sensorMode || "fused",
    calibrationSkipped: !!cal.skipped,
    calibration: {
      bias: cal.bias,
      convention: cal.convention,
      stationary: cal.stationary,
      sensorScale,
      guessed: cal.guessed,
      frameSign: cal.frameSign || 1,
      signKnown: !!cal.signKnown,
    },
    origin,
    gpsUsed,
    gpsRejected,
    gpsHeld,
    gaps,
    spikes,
    detrended: null,
    zuptEnabled: zuptOn,
    stillFraction,
    accelBias: bias.slice(),
    horizontalSigma: Math.sqrt(Math.max(0, kfE.Ppp + kfN.Ppp)),
    summary,
  };
}

function specificForceG(sample, sensorScale, g) {
  if (sample.raw) return norm(sample.raw) / g;
  if (sample.lin) return norm(add(sample.lin, [0, 0, g])) / g;
  return NaN;
}

function summarizeEmpty() {
  return {
    duration: 0,
    distance: 0,
    distanceGround: 0,
    displacement: 0,
    displacementGround: 0,
    maxSpeed: 0,
    maxSpeedGround: 0,
    avgSpeed: 0,
    maxAccel: 0,
    maxAccelG: 0,
    peakG: 0,
    elevationChange: 0,
    netElevation: 0,
    imuCount: 0,
    gpsCount: 0,
    gpsUsed: 0,
    gpsRejected: 0,
    gaps: 0,
    sampleRate: 0,
  };
}

export function summarize(out, extra = {}) {
  const n = out.t.length;
  if (!n) return summarizeEmpty();
  const duration = Math.max(0, out.t[n - 1] - out.t[0]);
  let distance = 0;
  let distanceGround = 0;
  let maxSpeed = 0;
  let maxSpeedGround = 0;
  let maxAccel = 0;
  let minU = Infinity;
  let maxU = -Infinity;
  let peakG = 0;
  for (let i = 0; i < n; i++) {
    const sp = Math.hypot(out.ve[i], out.vn[i], out.vu[i]);
    const spH = Math.hypot(out.ve[i], out.vn[i]);
    const am = Math.hypot(out.ae[i], out.an[i], out.au[i]);
    if (sp > maxSpeed) maxSpeed = sp;
    if (spH > maxSpeedGround) maxSpeedGround = spH;
    if (am > maxAccel) maxAccel = am;
    if (out.up[i] < minU) minU = out.up[i];
    if (out.up[i] > maxU) maxU = out.up[i];
    if (finite(out.specificG[i]) && out.specificG[i] > peakG) peakG = out.specificG[i];
    if (i > 0) {
      const de = out.east[i] - out.east[i - 1];
      const dn = out.north[i] - out.north[i - 1];
      const du = out.up[i] - out.up[i - 1];
      distance += Math.hypot(de, dn, du);
      distanceGround += Math.hypot(de, dn);
    }
  }
  const de = out.east[n - 1] - out.east[0];
  const dn = out.north[n - 1] - out.north[0];
  const du = out.up[n - 1] - out.up[0];
  return {
    duration,
    distance,
    distanceGround,
    displacement: Math.hypot(de, dn, du),
    displacementGround: Math.hypot(de, dn),
    maxSpeed,
    maxSpeedGround,
    avgSpeed: duration > 0 ? distanceGround / duration : 0,
    maxAccel,
    maxAccelG: maxAccel / G0,
    peakG,
    elevationChange: maxU - minU,
    netElevation: du,
    imuCount: extra.imuCount ?? n,
    gpsCount: extra.gpsCount ?? 0,
    gpsUsed: extra.gpsUsed ?? 0,
    gpsRejected: extra.gpsRejected ?? 0,
    gaps: extra.gaps ?? 0,
    sampleRate: duration > 0 ? ((extra.imuCount ?? n) - 1) / duration : 0,
  };
}

/** iOS webkitCompassHeading (clockwise from north) → W3C alpha. */
export function alphaFromCompassHeading(headingDeg) {
  return (360 - ((headingDeg % 360) + 360) % 360) % 360;
}
