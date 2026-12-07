const KEY = "motion-logger-settings";

export function defaultSettings() {
  return { sensorMode: "fused", calibrate: true, zupt: true };
}

export function normalizeSettings(raw) {
  const base = defaultSettings();
  if (!raw || typeof raw !== "object") return base;
  const sensorMode = raw.sensorMode === "gps" || raw.sensorMode === "motion" ? raw.sensorMode : "fused";
  return { sensorMode, calibrate: raw.calibrate !== false, zupt: raw.zupt !== false };
}

export function loadSettings() {
  try {
    return normalizeSettings(JSON.parse(localStorage.getItem(KEY) || "null"));
  } catch {
    return defaultSettings();
  }
}

export function saveSettings(settings) {
  const next = normalizeSettings(settings);
  try {
    localStorage.setItem(KEY, JSON.stringify(next));
  } catch {
    /* private mode */
  }
  return next;
}

export function describeSettings(settings) {
  const s = normalizeSettings(settings);
  const name =
    s.sensorMode === "gps" ? "GPS only" : s.sensorMode === "motion" ? "Motion sensors only" : "Fused (GPS + motion)";
  if (s.sensorMode === "gps") return name;
  const cal = s.calibrate ? "calibrated at start" : "no calibration";
  const zupt = s.zupt ? "zero-velocity correction" : "no zero-velocity correction";
  return `${name} · ${cal} · ${zupt}`;
}
