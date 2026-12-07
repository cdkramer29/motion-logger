import { alphaFromCompassHeading, computeTrack, G0, MAX_CAL_RESTARTS, SETTLE_SECONDS, CALIBRATION_SECONDS } from "./fusion.js";
import { CaptureSession } from "./capture.js";
import { generateDemo } from "./demo.js";
import { describeSettings, loadSettings, normalizeSettings, saveSettings } from "./settings.js";
import {
  convert,
  formatDistance,
  formatDuration,
  formatNumber,
  formatQuantity,
  chartScale,
  loadUnitPrefs,
  saveUnitPrefs,
} from "./units.js";
import { deleteSession, getSession, listSessions, packRecording, putSession, sessionToInputs } from "./storage.js";
import { buildCsv, buildJson, fileStamp } from "./export.js";
import { mountChart, stride } from "./charts.js";
import { mountPlot } from "./plot3d.js";

const prefs = loadUnitPrefs();
const state = {
  system: prefs.system,
  accel: prefs.accel,
  rec: null,
  session: null,
  track: null,
  wakeLock: null,
  geoId: null,
  latestOri: null,
  uiTimer: 0,
};

const $ = (id) => document.getElementById(id);

const charts = {
  pos: mountChart($("chart-pos"), $("readout-pos")),
  vel: mountChart($("chart-vel"), $("readout-vel")),
  acc: mountChart($("chart-acc"), $("readout-acc")),
};
const plot = mountPlot($("plot"));

const COLORS = [
  { name: "East (x)", color: "#6cb6ff" },
  { name: "North (y)", color: "#3ddc97" },
  { name: "Up (z)", color: "#f0c14e" },
];

function setBanner(text, kind) {
  const el = $("banner");
  if (!text) {
    el.hidden = true;
    el.textContent = "";
    return;
  }
  el.hidden = false;
  el.className = kind === "info" ? "banner info" : "banner";
  el.textContent = text;
}

function show(view) {
  $("view-home").hidden = view !== "home";
  $("view-logging").hidden = view !== "logging";
  $("view-results").hidden = view !== "results";
  $("view-settings").hidden = view !== "settings";
  if (view === "home") void renderHistory();
}

function fusionOptions(settings) {
  const s = normalizeSettings(settings);
  const calibrate = s.calibrate && s.sensorMode !== "gps";
  return {
    sensorMode: s.sensorMode,
    zupt: s.zupt,
    calibrationSkipped: !calibrate && s.sensorMode !== "gps",
    ...(calibrate ? {} : { calibrationSeconds: 0 }),
  };
}

function applyUnitButtons() {
  $("unit-metric").setAttribute("aria-pressed", state.system === "metric" ? "true" : "false");
  $("unit-imperial").setAttribute("aria-pressed", state.system === "imperial" ? "true" : "false");
  $("accel-native").textContent = state.system === "imperial" ? "ft/s²" : "m/s²";
  $("accel-native").setAttribute("aria-pressed", state.accel === "native" ? "true" : "false");
  $("accel-g").setAttribute("aria-pressed", state.accel === "g" ? "true" : "false");
}

function setSystem(system) {
  state.system = system;
  saveUnitPrefs(state.system, state.accel);
  applyUnitButtons();
  if (!$("view-results").hidden && state.track) renderResults();
  if (!$("view-logging").hidden) paintLogging();
  if (!$("view-home").hidden) void renderHistory();
}

function setAccel(accel) {
  state.accel = accel;
  saveUnitPrefs(state.system, state.accel);
  applyUnitButtons();
  if (state.track) renderResults();
}

function uid() {
  if (typeof crypto !== "undefined" && typeof crypto.randomUUID === "function") return crypto.randomUUID();
  return `m-${Date.now().toString(16)}-${Math.random().toString(16).slice(2)}`;
}

function finite(n) {
  return typeof n === "number" && Number.isFinite(n);
}

function hypot3(v) {
  if (!v) return NaN;
  return Math.hypot(v[0] || 0, v[1] || 0, v[2] || 0);
}

function newRecording(source) {
  const now = Date.now();
  return {
    id: uid(),
    source,
    startedAt: now,
    endedAt: now,
    wasHidden: false,
    label: source === "demo" ? "Simulated walk" : "Recording",
    t0Perf: performance.now(),
    simElapsed: 0,
    t: [],
    ax: [], ay: [], az: [],
    agx: [], agy: [], agz: [],
    ra: [], rb: [], rg: [],
    alpha: [], beta: [], gamma: [],
    gps: [],
    latest: null,
    latestGps: null,
    geoError: "",
    listening: false,
    raf: 0,
    finishing: false,
  };
}

function component(v, i) {
  return v && finite(v[i]) ? v[i] : NaN;
}

function pushMotionSample(sample) {
  const r = state.rec;
  r.t.push(sample.t);
  r.ax.push(component(sample.lin, 0));
  r.ay.push(component(sample.lin, 1));
  r.az.push(component(sample.lin, 2));
  r.agx.push(component(sample.raw, 0));
  r.agy.push(component(sample.raw, 1));
  r.agz.push(component(sample.raw, 2));
  r.ra.push(component(sample.gyro, 0));
  r.rb.push(component(sample.gyro, 1));
  r.rg.push(component(sample.gyro, 2));
  r.alpha.push(component(sample.ori, 0));
  r.beta.push(component(sample.ori, 1));
  r.gamma.push(component(sample.ori, 2));
  r.latest = sample;
}

function clock() {
  const r = state.rec;
  if (!r) return 0;
  return (performance.now() - r.tapPerf) / 1000;
}

function elapsedNow() {
  const r = state.rec;
  if (!r) return 0;
  if (r.source === "demo") return r.simElapsed || 0;
  if (!r.capture || r.capture.phase !== "logging") return 0;
  return Math.max(0, clock() - (r.capture.loggingOrigin || 0));
}

function sampleRate() {
  const r = state.rec;
  const nowT = elapsedNow();
  let c = 0;
  for (let i = r.t.length - 1; i >= 0; i--) {
    if (nowT - r.t[i] > 1) break;
    c++;
  }
  return c;
}

function fmtAccelMag(ms2) {
  if (!finite(ms2)) return "—";
  const native = formatQuantity(ms2, "mps2", state.system, "native", 2);
  const g = ms2 / G0;
  return `${native} · ${formatNumber(g, 2)} g`;
}

const RING_LEN = 2 * Math.PI * 52;

function paintPhase(rec) {
  const card = $("phase-card");
  const capture = rec.capture;
  if (!capture) return;
  if (capture.phase === "logging" && !rec.sawLogging) {
    rec.sawLogging = true;
    const armed = rec.settings && rec.settings.calibrate && rec.settings.sensorMode !== "gps";
    if (armed) rec.confirmUntil = performance.now() + 700;
  }
  const confirming = rec.sawLogging && performance.now() < rec.confirmUntil;
  const st = capture.status();
  const moved = st.movement;
  let tone = "logging";
  if (confirming) tone = "confirm";
  else if (st.phase === "settling") tone = "settling";
  else if (moved) tone = "moved";
  else if (st.phase === "calibrating") tone = "calibrating";
  $("view-logging").dataset.phase = tone;
  const showCard = st.phase !== "logging" || confirming;
  card.hidden = !showCard;
  card.className = `phase-card ${tone}`;
  $("elapsed").hidden = showCard;
  const ring = $("phase-ring");
  ring.style.strokeDasharray = `${RING_LEN}`;
  ring.style.strokeDashoffset = `${RING_LEN * (1 - (confirming ? 1 : st.progress))}`;
  $("phase-count").textContent = confirming ? "Go" : st.remaining.toFixed(1);
  if (confirming) {
    $("phase-title").textContent = "Logging";
    $("phase-detail").textContent = "Bias window captured. Keep the phone in view.";
    $("rec-label").textContent = "Logging";
    return;
  }
  if (st.phase === "settling") {
    $("phase-title").textContent = "Get ready";
    $("phase-detail").textContent = "Set the phone down and hold still. The tap is not recorded.";
    $("rec-label").textContent = "Get ready";
    return;
  }
  if (st.phase === "calibrating" && moved) {
    $("phase-title").textContent = "Movement detected — hold still";
    $("phase-detail").textContent = `Calibration restarted (${st.restarts} of ${MAX_CAL_RESTARTS}).`;
    $("rec-label").textContent = "Hold still";
    return;
  }
  if (st.phase === "calibrating") {
    $("phase-title").textContent = "Calibrating — hold still";
    $("phase-detail").textContent = st.restarts
      ? `Measuring bias again (${st.restarts} of ${MAX_CAL_RESTARTS} restarts used).`
      : "Measuring accelerometer bias.";
    $("rec-label").textContent = "Calibrating";
    return;
  }
  $("rec-label").textContent = rec.source === "demo" ? "Simulated" : "Recording";
}

function paintLogging() {
  const r = state.rec;
  if (!r) return;
  paintPhase(r);
  const elapsed = elapsedNow();
  $("elapsed").textContent = formatDuration(elapsed);
  const described = describeSettings(r.settings);
  if ($("log-mode")) $("log-mode").textContent = described;
  $("live-rate").textContent = r.t.length < 2 ? "—" : `${sampleRate()} Hz`;
  const gps = r.latestGps;
  if (r.geoError && !gps) {
    $("live-gps").textContent = r.geoError;
  } else if (!gps) {
    $("live-gps").textContent = r.source === "demo" ? "Waiting" : "Searching";
  } else {
    const age = (r.source === "demo" ? elapsed : clock()) - gps.t;
    const acc = convert(gps.accuracy || 0, "m", state.system);
    const accText = finite(gps.accuracy) ? `±${formatNumber(acc.value, acc.value >= 10 ? 0 : 1)} ${acc.unit}` : "fix";
    $("live-gps").textContent = age > 3 ? `Stale ${accText}` : accText;
  }
  const lin = r.latest?.lin;
  const raw = r.latest?.raw;
  let mag = NaN;
  let vec = null;
  if (lin && lin.some((v) => finite(v))) {
    mag = hypot3(lin);
    vec = lin;
    $("live-accel-label").textContent = "Linear accel";
  } else if (raw && raw.some((v) => finite(v))) {
    mag = hypot3(raw);
    vec = raw;
    $("live-accel-label").textContent = "Specific force";
  } else {
    $("live-accel-label").textContent = "Acceleration";
  }
  $("live-accel").textContent = fmtAccelMag(mag);
  if (r.source === "demo") $("live-wake").textContent = "Simulated";
  else if (state.wakeLock) $("live-wake").textContent = "Held";
  else $("live-wake").textContent = "Unavailable";
  const phase = r.capture ? r.capture.phase : "logging";
  if (phase === "settling") $("live-meta").textContent = "Waiting out the tap";
  else if (phase === "calibrating") $("live-meta").textContent = `${r.capture.status().windowSamples} calibration samples`;
  else $("live-meta").textContent = `${r.t.length} motion samples · ${r.gps.length} GPS fixes`;
  maybeWarnNoSamples(r);
  if (!vec) {
    $("live-vec").textContent = r.settings?.sensorMode === "gps"
      ? "Acceleration is computed from GPS speed after Stop"
      : "Waiting for motion samples";
    return;
  }
  const parts = ["x", "y", "z"].map((name, i) => {
    const q = convert(vec[i] || 0, "mps2", state.system, state.accel);
    return `${name} ${formatNumber(q.value, 2)}`;
  });
  $("live-vec").textContent = `${parts.join("   ")} ${convert(1, "mps2", state.system, state.accel).unit}`;
}

function previewFrom(track) {
  return {
    duration: track.summary.duration,
    distanceGround: track.summary.distanceGround,
    mode: track.mode,
    imuCount: track.summary.imuCount,
    gpsCount: track.summary.gpsCount,
    maxSpeed: track.summary.maxSpeedGround,
  };
}

function stopSensors() {
  window.removeEventListener("devicemotion", onMotion);
  window.removeEventListener("deviceorientation", onOrientation);
  if (state.geoId != null && navigator.geolocation) {
    navigator.geolocation.clearWatch(state.geoId);
    state.geoId = null;
  }
  if (state.wakeLock) {
    const lock = state.wakeLock;
    state.wakeLock = null;
    lock.release().catch(() => {});
  }
  if (state.uiTimer) {
    clearInterval(state.uiTimer);
    state.uiTimer = 0;
  }
  if (state.rec?.raf) cancelAnimationFrame(state.rec.raf);
}

async function finishRecording(discard) {
  const rec = state.rec;
  if (!rec || rec.finishing) return;
  rec.finishing = true;
  stopSensors();
  state.rec = null;
  const stillArming = rec.capture && rec.capture.phase !== "logging";
  const gpsOnly = rec.settings?.sensorMode === "gps";
  const enough = gpsOnly ? rec.gps.length >= 2 : rec.t.length >= 5;
  if (discard || stillArming || !enough) {
    show("home");
    return;
  }
  rec.endedAt = Date.now();
  const session = packRecording(rec);
  const inputs = sessionToInputs(session);
  let track;
  try {
    track = computeTrack(inputs.motion, inputs.gps, fusionOptions(session.settings));
  } catch (err) {
    setBanner(`Could not fuse this recording (${err.message || err}). The raw samples are still saved.`);
    track = computeTrack([], []);
  }
  session.preview = previewFrom(track);
  try {
    await putSession(session);
  } catch (err) {
    setBanner(`Saved in memory only — storage failed (${err.message || err}).`);
  }
  showResults(session, track);
}

function maybeWarnNoSamples(rec) {
  if (!rec || rec.warned || rec.source === "demo") return;
  if (!rec.capture || rec.capture.phase !== "logging") return;
  if (rec.t.length > 0) return;
  const waited = SETTLE_SECONDS + CALIBRATION_SECONDS + 1.5;
  if (clock() < waited) return;
  rec.warned = true;
  setBanner("No motion samples yet. This browser may not expose the sensors. On iPhone, use the Home Screen app, or run Simulate a walk.", "info");
}

function beginLogging(source, settings) {
  state.rec = newRecording(source);
  const rec = state.rec;
  rec.settings = normalizeSettings(settings);
  rec.tapPerf = performance.now();
  rec.confirmUntil = 0;
  rec.sawLogging = false;
  rec.warned = false;
  state.latestOri = null;
  const calibrate = rec.settings.calibrate && rec.settings.sensorMode !== "gps";
  rec.capture = new CaptureSession({
    calibrate,
    onSample: (sample) => {
      if (state.rec !== rec) return;
      pushMotionSample(sample);
    },
    onGps: (fix) => {
      if (state.rec !== rec) return;
      rec.gps.push(fix);
    },
  });
  show("logging");
  paintLogging();
  state.uiTimer = setInterval(() => {
    if (state.rec !== rec) return;
    if (rec.source === "device") rec.capture.advance((performance.now() - rec.tapPerf) / 1000);
    paintLogging();
  }, 100);
}

async function startWake() {
  if (!navigator.wakeLock?.request) return;
  try {
    const lock = await navigator.wakeLock.request("screen");
    if (!state.rec) {
      lock.release().catch(() => {});
      return;
    }
    state.wakeLock = lock;
    lock.addEventListener("release", () => {
      if (state.wakeLock === lock) state.wakeLock = null;
    });
    paintLogging();
  } catch {
    state.wakeLock = null;
    paintLogging();
  }
}

function startGeo() {
  if (!navigator.geolocation) {
    if (state.rec) state.rec.geoError = "No geolocation";
    return;
  }
  state.geoId = navigator.geolocation.watchPosition(onGeo, onGeoError, {
    enableHighAccuracy: true,
    maximumAge: 0,
    timeout: 20000,
  });
}

function onGeo(pos) {
  if (!state.rec || state.rec.source !== "device" || !state.rec.capture) return;
  const c = pos.coords;
  const fix = {
    t: (performance.now() - state.rec.tapPerf) / 1000,
    lat: c.latitude,
    lon: c.longitude,
    alt: c.altitude,
    speed: c.speed,
    heading: c.heading,
    accuracy: c.accuracy,
    altitudeAccuracy: c.altitudeAccuracy,
  };
  state.rec.latestGps = fix;
  state.rec.capture.ingestGps(fix);
  state.rec.geoError = "";
}

function onGeoError(err) {
  if (!state.rec) return;
  state.rec.geoError = err.code === 1 ? "Location denied" : err.code === 3 ? "Location timed out" : "No GPS fix";
}

function onOrientation(event) {
  let alpha = event.alpha;
  if (typeof event.webkitCompassHeading === "number" && Number.isFinite(event.webkitCompassHeading)) {
    alpha = alphaFromCompassHeading(event.webkitCompassHeading);
  }
  if (!finite(alpha) || !finite(event.beta) || !finite(event.gamma)) return;
  state.latestOri = [alpha, event.beta, event.gamma];
}

function onMotion(event) {
  if (!state.rec || state.rec.source !== "device" || !state.rec.capture) return;
  const a = event.acceleration;
  const ag = event.accelerationIncludingGravity;
  const rr = event.rotationRate;
  const sample = {
    t: (performance.now() - state.rec.tapPerf) / 1000,
    lin: a && finite(a.x) && finite(a.y) && finite(a.z) ? [a.x, a.y, a.z] : null,
    raw: ag && finite(ag.x) && finite(ag.y) && finite(ag.z) ? [ag.x, ag.y, ag.z] : null,
    gyro: rr && finite(rr.alpha) && finite(rr.beta) && finite(rr.gamma) ? [rr.alpha, rr.beta, rr.gamma] : null,
    ori: state.latestOri ? state.latestOri.slice() : null,
  };
  state.rec.latest = sample;
  state.rec.capture.ingestMotion(sample);
}

async function onStart() {
  if (state.rec) return;
  setBanner("");
  const settings = loadSettings();
  const useMotion = settings.sensorMode !== "gps";
  const useGps = settings.sensorMode !== "motion";
  const asks = [];
  if (useMotion) {
    try {
      if (typeof DeviceMotionEvent !== "undefined" && typeof DeviceMotionEvent.requestPermission === "function") {
        asks.push(DeviceMotionEvent.requestPermission());
      }
      if (typeof DeviceOrientationEvent !== "undefined" && typeof DeviceOrientationEvent.requestPermission === "function") {
        asks.push(DeviceOrientationEvent.requestPermission());
      }
    } catch {
      setBanner("Motion permission has to be requested from a tap in the Home Screen app. Open the icon and tap Start again.");
      return;
    }
  }
  beginLogging("device", settings);
  if (useGps) startGeo();
  void startWake();
  const token = state.rec;
  if (!useMotion) return;
  try {
    const perms = await Promise.all(asks);
    if (state.rec !== token) return;
    if (perms.some((p) => p !== "granted")) {
      await finishRecording(true);
      setBanner("Motion access was denied. On iPhone, allow Motion & Orientation for Safari (Settings → Safari, or Settings → Privacy & Security → Motion & Fitness), then tap Start again.");
      return;
    }
  } catch {
    if (state.rec !== token) return;
    await finishRecording(true);
    setBanner("iOS blocked the motion request. Add the page to the Home Screen, open it from the icon, and tap Start.");
    return;
  }
  if (state.rec !== token) return;
  window.addEventListener("devicemotion", onMotion);
  window.addEventListener("deviceorientation", onOrientation);
  state.rec.listening = true;
}

function recordingFromDemo(demo, startedAt, settings) {
  const rec = newRecording("demo");
  rec.settings = normalizeSettings(settings);
  rec.startedAt = startedAt;
  rec.endedAt = startedAt + Math.round(demo.duration * 1000);
  rec.label = demo.label;
  if (rec.settings.sensorMode !== "gps") {
    for (const sample of demo.motion) pushOnto(rec, sample);
  }
  rec.gps = rec.settings.sensorMode === "motion" ? [] : demo.gps.map((g) => ({ ...g }));
  return rec;
}

function pushOnto(rec, sample) {
  const prev = state.rec;
  state.rec = rec;
  pushMotionSample(sample);
  state.rec = prev;
}

async function runDemo(immediate) {
  if (state.rec) return;
  setBanner("");
  const settings = loadSettings();
  const demo = generateDemo({ noise: 0.65, seed: 11, gpsSigma: 1.7, gpsAccuracy: 5 });
  if (immediate) {
    const startedAt = Date.now() - Math.round(demo.duration * 1000);
    const rec = recordingFromDemo(demo, startedAt, settings);
    const session = packRecording(rec);
    const track = computeTrack(sessionToInputs(session).motion, session.gps, fusionOptions(settings));
    session.preview = previewFrom(track);
    try {
      await putSession(session);
    } catch (err) {
      setBanner(`Could not store the demo (${err.message || err}).`);
    }
    showResults(session, track);
    return;
  }
  const phased = settings.sensorMode !== "gps" && settings.calibrate;
  if (!phased) {
    beginLogging("demo", { ...settings, calibrate: false });
    const token = state.rec;
    const useMotion = settings.sensorMode !== "gps";
    const useGps = settings.sensorMode !== "motion";
    if (useMotion) {
      for (const sample of demo.motion) token.capture.ingestMotion(sample);
    }
    if (useGps) {
      for (const fix of demo.gps) {
        token.latestGps = fix;
        token.capture.ingestGps(fix);
      }
    }
    token.simElapsed = token.t.length ? token.t[token.t.length - 1] : demo.duration;
    void finishRecording(false);
    return;
  }
  beginLogging("demo", settings);
  const token = state.rec;
  const useGps = settings.sensorMode !== "motion";
  token.startedAt = Date.now() - Math.round(demo.duration * 1000);
  let i = 0;
  let g = 0;
  const speed = 14;
  let logWall0 = 0;
  const frame = (now) => {
    if (state.rec !== token) return;
    const wall = (now - token.tapPerf) / 1000;
    if (token.capture.phase !== "logging") {
      token.capture.advance(wall);
      while (i < demo.motion.length) {
        const capT = SETTLE_SECONDS + demo.motion[i].t;
        if (capT > wall + 1e-9) break;
        token.latest = demo.motion[i];
        token.capture.ingestMotion({ ...demo.motion[i], t: capT });
        i++;
      }
      while (useGps && g < demo.gps.length) {
        const capT = SETTLE_SECONDS + demo.gps[g].t;
        if (capT > wall + 1e-9) break;
        token.latestGps = demo.gps[g];
        token.capture.ingestGps({ ...demo.gps[g], t: capT });
        g++;
      }
      token.simElapsed = 0;
      if (token.capture.phase !== "logging") {
        token.raf = requestAnimationFrame(frame);
        return;
      }
      logWall0 = now;
    }
    const sim = CALIBRATION_SECONDS + ((now - logWall0) / 1000) * speed;
    while (i < demo.motion.length && demo.motion[i].t <= sim + 1e-9) {
      token.latest = demo.motion[i];
      token.capture.ingestMotion({ ...demo.motion[i], t: SETTLE_SECONDS + demo.motion[i].t });
      i++;
    }
    while (useGps && g < demo.gps.length && demo.gps[g].t <= sim + 1e-9) {
      token.latestGps = demo.gps[g];
      token.capture.ingestGps({ ...demo.gps[g], t: SETTLE_SECONDS + demo.gps[g].t });
      g++;
    }
    token.simElapsed = token.t.length ? token.t[token.t.length - 1] : 0;
    if (i >= demo.motion.length && (!useGps || g >= demo.gps.length)) {
      void finishRecording(false);
      return;
    }
    token.raf = requestAnimationFrame(frame);
  };
  token.raf = requestAnimationFrame(frame);
}

function modeLabel(mode) {
  if (mode === "fused") return "GPS fused";
  if (mode === "gps-weak") return "Coarse GPS";
  return "IMU only";
}

function caveatsFor(session, track) {
  const list = (track.caveats || []).slice();
  if (session.source === "demo") {
    list.unshift("Simulated walk, not a recording from this phone. The same fusion code runs on these samples.");
  }
  if (session.wasHidden) {
    list.push("This page was hidden during the log. iOS pauses sensors in the background, and those gaps were not integrated.");
  }
  return list;
}

function stat(value, label) {
  const article = document.createElement("article");
  article.className = "stat";
  const strong = document.createElement("strong");
  strong.textContent = value;
  const span = document.createElement("span");
  span.textContent = label;
  article.append(strong, span);
  return article;
}

function fmtDist(meters) {
  const d = formatDistance(meters, state.system);
  const digits = d.unit === "km" || d.unit === "mi" ? 2 : d.value >= 100 ? 0 : 1;
  return `${formatNumber(d.value, digits)} ${d.unit}`;
}

function fillLegend(el) {
  el.replaceChildren();
  for (const item of COLORS) {
    const span = document.createElement("span");
    const swatch = document.createElement("i");
    swatch.style.background = item.color;
    span.append(swatch, document.createTextNode(item.name));
    el.append(span);
  }
}

function chartSpec(track, ys, kind) {
  let maxAbs = 0;
  for (const arr of ys) {
    for (let i = 0; i < arr.length; i++) {
      const a = Math.abs(arr[i]);
      if (a > maxAbs) maxAbs = a;
    }
  }
  const scale = chartScale(kind, state.system, state.accel, maxAbs);
  const series = ys.map((arr, idx) => {
    const y = new Array(arr.length);
    for (let i = 0; i < arr.length; i++) y[i] = arr[i] * scale.mul;
    const down = stride(track.t, y, 900);
    return { name: COLORS[idx].name, color: COLORS[idx].color, x: down.x, y: down.y };
  });
  return { series, yUnit: scale.unit, xLabel: "s" };
}

function renderResults() {
  const { session, track } = state;
  if (!session || !track) return;
  applyUnitButtons();
  const s = track.summary;
  $("result-title").textContent = session.label || "Session";
  const when = new Date(session.startedAt);
  $("result-when").textContent = `${when.toLocaleString(undefined, {
    month: "short",
    day: "numeric",
    hour: "numeric",
    minute: "2-digit",
  })} · ${formatDuration(s.duration)}`;
  const chip = $("result-mode");
  chip.textContent = track.sensorMode === "gps" ? "GPS only" : track.sensorMode === "motion" ? "Motion only" : modeLabel(track.mode);
  chip.className = track.sensorMode === "gps" || track.mode === "gps-weak" ? "chip weak" : track.mode === "fused" ? "chip" : "chip imu";
  $("result-settings").textContent = describeSettings(session.settings);
  const still = $("result-still");
  if (track.sensorMode === "gps") {
    still.hidden = true;
  } else if (track.zuptEnabled === false) {
    still.hidden = false;
    const pct = Math.round((track.stillFraction || 0) * 100);
    still.textContent = `Zero-velocity correction was off. The phone looked still for ${pct}% of the recording, and that was not applied.`;
  } else {
    still.hidden = false;
    const pct = Math.round((track.stillFraction || 0) * 100);
    still.textContent = `Detected still for ${pct}% of the recording.`;
  }
  $("acc-heading").textContent = track.sensorMode === "gps" ? "Acceleration (from GPS)" : "Acceleration";

  const sigma = finite(track.horizontalSigma) ? fmtDist(track.horizontalSigma) : "—";
  const stats = $("stats");
  stats.replaceChildren(
    stat(formatDuration(s.duration), "Duration"),
    stat(fmtDist(s.distanceGround), "Distance"),
    stat(fmtDist(s.displacementGround), "Displacement"),
    stat(formatQuantity(s.maxSpeedGround, "mps", state.system, "native", 2), "Max speed"),
    stat(formatQuantity(s.avgSpeed, "mps", state.system, "native", 2), "Average speed"),
    stat(formatQuantity(s.maxAccel, "mps2", state.system, state.accel, 2), "Max acceleration"),
    stat(`${formatNumber(s.maxAccelG, 2)} g`, "Max acceleration (g)"),
    stat(`${formatNumber(s.peakG, 2)} g`, "Peak specific force"),
    stat(fmtDist(s.elevationChange), "Elevation change"),
    stat(fmtDist(s.netElevation), "Net elevation"),
    stat(String(s.imuCount), "IMU samples"),
    stat(`${s.gpsUsed} / ${s.gpsCount}`, "GPS fixes used"),
    stat(s.sampleRate ? `${formatNumber(s.sampleRate, s.sampleRate >= 10 ? 0 : 1)} Hz` : "—", "Sample rate"),
    stat(String(s.gaps), "Time gaps"),
    stat(sigma, "Filter σ (model)"),
    stat(fmtDist(s.distance), "3D distance"),
  );

  const origin = $("result-origin");
  if (track.origin) {
    origin.textContent = `Origin ${track.origin.lat.toFixed(5)}, ${track.origin.lon.toFixed(5)}, ${formatQuantity(track.origin.alt || 0, "m", state.system, "native", 1)}. Charts follow the unit toggle. The saved file stays in SI. Filter σ is the model's spread, not a surveyed error.`;
  } else {
    origin.textContent = "No GPS origin. East, North, and Up start at the phone's position when logging began. Filter σ is only the model's uncertainty.";
  }

  const list = $("caveats");
  list.replaceChildren();
  for (const text of caveatsFor(session, track)) {
    const li = document.createElement("li");
    li.textContent = text;
    list.append(li);
  }

  fillLegend($("legend-pos"));
  fillLegend($("legend-vel"));
  fillLegend($("legend-acc"));
  charts.pos.setSpec(chartSpec(track, [track.east, track.north, track.up], "m"));
  charts.vel.setSpec(chartSpec(track, [track.ve, track.vn, track.vu], "mps"));
  charts.acc.setSpec(chartSpec(track, [track.ae, track.an, track.au], "mps2"));
  const distScale = state.system === "imperial" ? convert(1, "m", "imperial").value : 1;
  const distUnit = state.system === "imperial" ? "ft" : "m";
  plot.setData(track.east, track.north, track.up, distScale, distUnit);
}

function showResults(session, track) {
  state.session = session;
  state.track = track;
  show("results");
  requestAnimationFrame(() => {
    renderResults();
    requestAnimationFrame(() => {
      charts.pos.resize();
      charts.vel.resize();
      charts.acc.resize();
      plot.resize();
    });
  });
}

async function renderHistory() {
  const list = $("history");
  let rows = [];
  try {
    rows = await listSessions();
  } catch {
    rows = [];
  }
  list.replaceChildren();
  if (!rows.length) {
    const li = document.createElement("li");
    li.className = "empty";
    li.textContent = "No sessions yet.";
    list.append(li);
    return;
  }
  for (const row of rows) {
    const li = document.createElement("li");
    const open = document.createElement("button");
    open.type = "button";
    open.className = "session";
    const strong = document.createElement("strong");
    const when = new Date(row.startedAt);
    strong.textContent = when.toLocaleString(undefined, { month: "short", day: "numeric", hour: "numeric", minute: "2-digit" });
    const span = document.createElement("span");
    const dist = row.preview ? fmtDist(row.preview.distanceGround) : "—";
    const dur = row.preview ? formatDuration(row.preview.duration) : "—";
    const mode = row.preview ? modeLabel(row.preview.mode) : "";
    span.textContent = `${row.label || "Recording"} · ${dur} · ${dist} · ${mode}`;
    open.append(strong, span);
    open.addEventListener("click", () => void openSession(row.id));
    const trash = document.createElement("button");
    trash.type = "button";
    trash.className = "trash";
    trash.textContent = "Del";
    trash.setAttribute("aria-label", `Delete session from ${strong.textContent}`);
    trash.addEventListener("click", async () => {
      if (trash.dataset.confirm !== "1") {
        trash.dataset.confirm = "1";
        trash.textContent = "Yes";
        setTimeout(() => {
          trash.dataset.confirm = "";
          trash.textContent = "Del";
        }, 2200);
        return;
      }
      await deleteSession(row.id);
      if (state.session?.id === row.id) {
        state.session = null;
        state.track = null;
      }
      void renderHistory();
    });
    li.append(open, trash);
    list.append(li);
  }
}

async function openSession(id) {
  setBanner("");
  const session = await getSession(id);
  if (!session) {
    setBanner("That session is no longer on this phone.");
    void renderHistory();
    return;
  }
  const inputs = sessionToInputs(session);
  const track = computeTrack(inputs.motion, inputs.gps, fusionOptions(session.settings));
  showResults(session, track);
}

async function download(kind, share) {
  if (!state.session || !state.track) return;
  const stamp = fileStamp(state.session.startedAt);
  const name = kind === "csv" ? `motion-${stamp}.csv` : `motion-${stamp}.json`;
  const text = kind === "csv" ? buildCsv(state.session, state.track) : buildJson(state.session, state.track);
  const type = kind === "csv" ? "text/csv" : "application/json";
  const file = new File([text], name, { type });
  if (share && navigator.canShare && navigator.canShare({ files: [file] })) {
    try {
      await navigator.share({ files: [file], title: name });
      return;
    } catch (err) {
      if (err && err.name === "AbortError") return;
    }
  }
  const a = document.createElement("a");
  const url = URL.createObjectURL(file);
  a.href = url;
  a.download = name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 2500);
}

function registerSw() {
  if (!("serviceWorker" in navigator)) return;
  const go = () => navigator.serviceWorker.register("./sw.js").catch(() => {});
  if (document.readyState === "complete") go();
  else window.addEventListener("load", go);
}

document.addEventListener("visibilitychange", () => {
  if (!state.rec) return;
  if (document.visibilityState === "hidden") state.rec.wasHidden = true;
  else void startWake();
});

window.addEventListener("resize", () => {
  if ($("view-results").hidden) return;
  charts.pos.resize();
  charts.vel.resize();
  charts.acc.resize();
  plot.resize();
});

$("unit-metric").addEventListener("click", () => setSystem("metric"));
$("unit-imperial").addEventListener("click", () => setSystem("imperial"));
$("accel-native").addEventListener("click", () => setAccel("native"));
$("accel-g").addEventListener("click", () => setAccel("g"));
function syncSettingsForm() {
  const settings = loadSettings();
  for (const input of document.querySelectorAll('input[name="sensor-mode"]')) {
    input.checked = input.value === settings.sensorMode;
  }
  const gpsOnly = settings.sensorMode === "gps";
  $("calibrate-toggle").checked = gpsOnly ? false : settings.calibrate;
  $("calibrate-toggle").disabled = gpsOnly;
  $("zupt-toggle").checked = gpsOnly ? false : settings.zupt;
  $("zupt-toggle").disabled = gpsOnly;
  $("settings-help").textContent = gpsOnly
    ? "GPS only does not use the accelerometer, so there is no still calibration. Acceleration on the results screen is the change in GPS velocity."
    : settings.calibrate
      ? "After Start the app discards about a second so the tap is not recorded, then holds still for 1.5 s to estimate accelerometer bias."
      : "Logging starts immediately with zero accelerometer bias. The results will say calibration was off.";
  $("zupt-help").textContent = gpsOnly
    ? "Zero-velocity correction does not apply to GPS-only recordings."
    : "While the phone is still, hold velocity at zero and follow a slow accelerometer bias. On by default. A smooth coast with no GPS looks the same as sitting still, so it is held too.";
}

function readSettingsForm() {
  const picked = document.querySelector('input[name="sensor-mode"]:checked');
  const prev = loadSettings();
  const sensorMode = picked ? picked.value : "fused";
  const calibrate = sensorMode === "gps" ? prev.calibrate : $("calibrate-toggle").checked;
  const zupt = sensorMode === "gps" ? prev.zupt : $("zupt-toggle").checked;
  return saveSettings({ sensorMode, calibrate, zupt });
}

$("open-settings").addEventListener("click", () => {
  syncSettingsForm();
  show("settings");
});
$("settings-done").addEventListener("click", () => {
  readSettingsForm();
  show("home");
});
for (const input of document.querySelectorAll('input[name="sensor-mode"]')) {
  input.addEventListener("change", () => {
    readSettingsForm();
    syncSettingsForm();
  });
}
$("calibrate-toggle").addEventListener("change", () => {
  readSettingsForm();
  syncSettingsForm();
});
$("zupt-toggle").addEventListener("change", () => {
  readSettingsForm();
  syncSettingsForm();
});
$("start").addEventListener("click", () => void onStart());
$("simulate").addEventListener("click", () => void runDemo(false));
$("stop").addEventListener("click", () => void finishRecording(false));
$("back").addEventListener("click", () => {
  show("home");
});
$("plot-reset").addEventListener("click", () => plot.reset());
$("export-csv").addEventListener("click", () => void download("csv", false));
$("export-json").addEventListener("click", () => void download("json", false));
$("export-share").addEventListener("click", () => void download("csv", true));
$("delete-session").addEventListener("click", async () => {
  const btn = $("delete-session");
  if (!state.session) return;
  if (btn.dataset.confirm !== "1") {
    btn.dataset.confirm = "1";
    btn.textContent = "Confirm delete";
    setTimeout(() => {
      btn.dataset.confirm = "";
      btn.textContent = "Delete";
    }, 2200);
    return;
  }
  await deleteSession(state.session.id);
  state.session = null;
  state.track = null;
  btn.dataset.confirm = "";
  btn.textContent = "Delete";
  show("home");
});

applyUnitButtons();
registerSw();
void renderHistory();

const demoParam = new URLSearchParams(location.search).get("demo");
if (demoParam === "results" || demoParam === "1") void runDemo(true);
else if (demoParam === "logging") void runDemo(false);

window.__motionLogger = {
  computeTrack,
  buildCsv: () => (state.session && state.track ? buildCsv(state.session, state.track) : ""),
  getState: () => ({
    view: $("view-results").hidden ? ($("view-logging").hidden ? "home" : "logging") : "results",
    mode: state.track?.mode || null,
    summary: state.track?.summary || null,
    samples: state.rec?.t.length || state.session?.motion?.t.length || 0,
  }),
};
