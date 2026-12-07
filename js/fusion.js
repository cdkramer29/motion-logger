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
 * When a fix is rejected or missing, the track is IMU-only and a stop-to-stop
 * detrend removes a constant accel bias if the phone was still at both ends.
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
  const gyro = s.gyro
    ? vec3(s.gyro[0], s.gyro[1], s.gyro[2])
    : vec3(s.ra, s.rb, s.rg);
  let ori = null;
  if (s.ori && finite(s.ori[0]) && finite(s.ori[1]) && finite(s.ori[2])) {
    ori = [s.ori[0], s.ori[1], s.ori[2]];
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

function quietAtEnd(samples, cal, g) {
  if (samples.length < 4) return { quiet: false, decel: false };
  const tEnd = samples[samples.length - 1].t;
  const quiet = [];
  const before = [];
  for (const s of samples) {
    const age = tEnd - s.t;
    const R = orientationOf(s);
    const src = cal.linIncludesGravity ? { ...s, lin: null } : s;
    const k = kinematicDevice(src, R, cal.convention, g, cal.frameSign || 1);
    if (!k) continue;
    const a = sub(k, cal.bias);
    const rec = { t: s.t, a: mulMatVec(R, a), gyro: s.gyro ? norm(s.gyro) : 0 };
    if (age <= 0.7) quiet.push(rec);
    else if (age <= 2.4) before.push(rec);
  }
  if (quiet.length < 3) return { quiet: false, decel: false };
  let rms = 0;
  let gmean = 0;
  for (const q of quiet) {
    rms += norm(q.a) ** 2;
    gmean += q.gyro;
  }
  rms = Math.sqrt(rms / quiet.length);
  gmean /= quiet.length;
  const isQuiet = rms < 0.55 && gmean < 20;
  // A coast is quiet both at the end and just before it. A real stop has a
  // braking acceleration and then goes quiet. Only that pattern is detrended.
  let beforeRms = 0;
  if (before.length) {
    for (const b of before) beforeRms += norm(b.a) ** 2;
    beforeRms = Math.sqrt(beforeRms / before.length);
  }
  return { quiet: isQuiet, decel: beforeRms > 0.35 && rms < beforeRms * 0.55, rms };
}

function detrendStopToStop(out) {
  const n = out.t.length;
  if (n < 4) return null;
  const T = out.t[n - 1] - out.t[0];
  if (T < 0.5) return null;
  let ve = 0;
  let vn = 0;
  let vu = 0;
  for (let i = 1; i < n; i++) {
    const dt = out.t[i] - out.t[i - 1];
    if (!(dt > 0) || dt > 0.25) continue;
    ve += out.ae[i] * dt;
    vn += out.an[i] * dt;
    vu += out.au[i] * dt;
  }
  const dA = [ve / T, vn / T, vu / T];
  ve = vn = vu = 0;
  let pe = 0;
  let pn = 0;
  let pu = 0;
  out.east[0] = 0;
  out.north[0] = 0;
  out.up[0] = 0;
  out.ve[0] = 0;
  out.vn[0] = 0;
  out.vu[0] = 0;
  for (let i = 1; i < n; i++) {
    const dt = out.t[i] - out.t[i - 1];
    out.ae[i] -= dA[0];
    out.an[i] -= dA[1];
    out.au[i] -= dA[2];
    if (dt > 0 && dt <= 0.25) {
      pe += ve * dt + 0.5 * out.ae[i] * dt * dt;
      pn += vn * dt + 0.5 * out.an[i] * dt * dt;
      pu += vu * dt + 0.5 * out.au[i] * dt * dt;
      ve += out.ae[i] * dt;
      vn += out.an[i] * dt;
      vu += out.au[i] * dt;
    }
    out.east[i] = pe;
    out.north[i] = pn;
    out.up[i] = pu;
    out.ve[i] = ve;
    out.vn[i] = vn;
    out.vu[i] = vu;
  }
  return { dA, magnitude: norm(dA) };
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

  const events = [
    ...samples.map((s) => ({ kind: "m", t: s.t, s })),
    ...gpsList.map((s) => ({ kind: "g", t: s.t, s })),
  ];
  events.sort((a, b) => a.t - b.t || (a.kind === "m" ? -1 : 1));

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
  let gaps = 0;
  let spikes = 0;
  let seenOrientation = false;
  const accuracies = [];
  let verticalGps = false;
  let lastGpsTime = null;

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

  for (const ev of events) {
    if (ev.kind === "m") {
      const s = ev.s;
      if (s.ori) seenOrientation = true;
      if (lastT == null) {
        lastT = s.t;
        push(s.t, [0, 0, 0], specificForceG(s, sensorScale, g));
        continue;
      }
      let dt = s.t - lastT;
      if (!(dt > 0)) continue;
      if (dt > gapSeconds) {
        gaps++;
        kfE.Ppp += 25;
        kfN.Ppp += 25;
        kfU.Ppp += 36;
        lastT = s.t;
        push(s.t, [0, 0, 0], specificForceG(s, sensorScale, g));
        continue;
      }
      const R = orientationOf(s);
      const src = cal.linIncludesGravity ? { ...s, lin: null } : s;
      const kin = kinematicDevice(src, R, cal.convention, g, cal.frameSign || 1);
      let aW = [0, 0, 0];
      if (kin) {
        const aD = sub(kin, cal.bias);
        aW = mulMatVec(R, aD);
        if (norm(aW) > 60) {
          aW = [0, 0, 0];
          spikes++;
        }
      }
      const gyroMag = s.gyro ? norm(s.gyro) : 0;
      const spin = gyroMag > 80 ? 2.2 : gyroMag > 35 ? 1.5 : 1;
      kfE.predict(aW[0], dt, 0.55 * spin);
      kfN.predict(aW[1], dt, 0.55 * spin);
      kfU.predict(aW[2], dt, 1.3 * spin);
      lastT = s.t;
      push(s.t, aW, specificForceG(s, sensorScale, g));
    } else if (out.t.length) {
      const fix = ev.s;
      const acc = finite(fix.accuracy) ? fix.accuracy : 30;
      if (acc > 80) {
        gpsRejected++;
        continue;
      }
      if (!origin) {
        origin = {
          lat: fix.lat,
          lon: fix.lon,
          alt: finite(fix.alt) ? fix.alt : 0,
        };
        anchor = [kfE.p, kfN.p, kfU.p];
        lastGpsIndex = out.t.length - 1;
        lastGpsTime = fix.t;
        gpsUsed++;
        accuracies.push(acc);
        continue;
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
      const allow =
        Math.max(80, acc * 6) +
        Math.hypot(kfE.v, kfN.v) * dtGps +
        30 * dtGps;
      if (jump > allow) {
        gpsRejected++;
        continue;
      }
      const before = {
        pe: kfE.p,
        pn: kfN.p,
        pu: kfU.p,
        ve: kfE.v,
        vn: kfN.v,
        vu: kfU.v,
      };
      const sigmaH = Math.max(acc, 4);
      kfE.updatePos(zE, sigmaH);
      kfN.updatePos(zN, sigmaH);
      // Phone altitude is often tens of metres off. Only a tight reported
      // accuracy is allowed to move height; otherwise the vertical channel
      // stays on the IMU and the UI says so.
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
      spread(out.east, lastGpsIndex, idx, kfE.p - before.pe);
      spread(out.north, lastGpsIndex, idx, kfN.p - before.pn);
      spread(out.up, lastGpsIndex, idx, kfU.p - before.pu);
      spread(out.ve, lastGpsIndex, idx, kfE.v - before.ve);
      spread(out.vn, lastGpsIndex, idx, kfN.v - before.vn);
      spread(out.vu, lastGpsIndex, idx, kfU.v - before.vu);
      // Keep the live filter state equal to the corrected endpoint.
      kfE.p = out.east[idx];
      kfN.p = out.north[idx];
      kfU.p = out.up[idx];
      kfE.v = out.ve[idx];
      kfN.v = out.vn[idx];
      kfU.v = out.vu[idx];
      lastGpsIndex = idx;
      lastGpsTime = fix.t;
      gpsUsed++;
      accuracies.push(acc);
    }
  }

  const end = quietAtEnd(samples, cal, g);
  let detrended = null;
  // A coast is quiet at the end too. Only detrend a track that never really
  // moved, or one that shows a braking acceleration and then goes quiet.
  const neverMoved = end.quiet && !motionWasReal(out);
  if (gpsUsed === 0 && cal.stationary && end.quiet && (end.decel || neverMoved)) {
    detrended = detrendStopToStop(out);
  }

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
      "Motion sensors only. GPS was not fused. If the phone was still at the start and after a real stop, a constant drift is removed; otherwise position is plain double-integrated acceleration.",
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
  if (detrended) {
    caveats.push(
      `IMU-only stop-to-stop detrend removed a constant drift of ${detrended.magnitude.toFixed(3)} m/s², assuming the phone was still at the start and after a real stop at the end. A coast that never slows down is not detrended.`,
    );
  } else if (mode === "imu-only" && !end.quiet) {
    caveats.push(
      "The phone was still moving when the log stopped, so the IMU-only drift was left in place. Hold still for a second before stopping if you need a cleaner IMU track.",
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
    gaps,
    spikes,
    detrended,
    horizontalSigma: Math.sqrt(Math.max(0, kfE.Ppp + kfN.Ppp)),
    summary,
  };
}

function specificForceG(sample, sensorScale, g) {
  if (sample.raw) return norm(sample.raw) / g;
  if (sample.lin) return norm(add(sample.lin, [0, 0, g])) / g;
  return NaN;
}

function motionWasReal(out) {
  let hot = 0;
  for (let i = 0; i < out.ae.length; i++) {
    if (Math.hypot(out.ae[i], out.an[i], out.au[i]) > 0.6) hot++;
  }
  return hot >= 5 && hot > out.ae.length * 0.04;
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
