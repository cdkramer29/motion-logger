/** Unit conversion for display. Fusion and storage stay in SI. */

export const G0 = 9.80665;
const FT_PER_M = 3.280839895013123;
const MPH_PER_MPS = 2.2369362920544025;
const MI_PER_M = 0.0006213711922373339;

export function loadUnitPrefs() {
  let system = "metric";
  let accel = "native";
  try {
    const s = localStorage.getItem("motion-logger-units");
    const a = localStorage.getItem("motion-logger-accel");
    if (s === "imperial" || s === "metric") system = s;
    if (a === "g" || a === "native") accel = a;
  } catch {
    /* private mode */
  }
  return { system, accel };
}

export function saveUnitPrefs(system, accel) {
  try {
    localStorage.setItem("motion-logger-units", system);
    localStorage.setItem("motion-logger-accel", accel);
  } catch {
    /* ignore */
  }
}

/** Convert an SI value for display. kind is 'm' | 'mps' | 'mps2'. */
export function convert(valueSi, kind, system, accelDisplay = "native") {
  if (!Number.isFinite(valueSi)) return { value: NaN, unit: "" };
  if (kind === "mps2" && accelDisplay === "g") {
    return { value: valueSi / G0, unit: "g" };
  }
  if (system === "imperial") {
    if (kind === "m") return { value: valueSi * FT_PER_M, unit: "ft" };
    if (kind === "mps") return { value: valueSi * MPH_PER_MPS, unit: "mph" };
    if (kind === "mps2") return { value: valueSi * FT_PER_M, unit: "ft/s²" };
  }
  if (kind === "m") return { value: valueSi, unit: "m" };
  if (kind === "mps") return { value: valueSi, unit: "m/s" };
  return { value: valueSi, unit: "m/s²" };
}

/** Summary distances: m/km or ft/mi. */
export function formatDistance(meters, system) {
  if (!Number.isFinite(meters)) return { value: NaN, unit: system === "imperial" ? "ft" : "m" };
  if (system === "imperial") {
    const ft = meters * FT_PER_M;
    if (Math.abs(ft) >= 5280) return { value: meters * MI_PER_M, unit: "mi" };
    return { value: ft, unit: "ft" };
  }
  if (Math.abs(meters) >= 1000) return { value: meters / 1000, unit: "km" };
  return { value: meters, unit: "m" };
}

export function formatNumber(value, digits) {
  if (!Number.isFinite(value)) return "—";
  const a = Math.abs(value);
  const d = digits ?? (a >= 100 ? 1 : a >= 10 ? 2 : 2);
  const s = value.toFixed(d);
  if (Object.is(Number(s), -0)) return (0).toFixed(d);
  return s;
}

export function formatQuantity(valueSi, kind, system, accelDisplay, digits) {
  const c = convert(valueSi, kind, system, accelDisplay);
  return `${formatNumber(c.value, digits)} ${c.unit}`;
}

export function formatDuration(seconds) {
  if (!Number.isFinite(seconds) || seconds < 0) return "—";
  const s = Math.floor(seconds % 60);
  const m = Math.floor(seconds / 60) % 60;
  const h = Math.floor(seconds / 3600);
  const tenths = Math.floor((seconds % 1) * 10);
  if (h > 0) {
    return `${h}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}`;
  }
  return `${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}.${tenths}`;
}

/** Axis scale for charts. Large metric distances switch to km; imperial speed stays mph. */
export function chartScale(kind, system, accelDisplay, maxAbsSi) {
  if (kind === "mps2" && accelDisplay === "g") {
    return { mul: 1 / G0, unit: "g" };
  }
  if (kind === "m" && system !== "imperial" && maxAbsSi >= 2000) {
    return { mul: 0.001, unit: "km" };
  }
  if (kind === "m" && system === "imperial" && maxAbsSi * FT_PER_M >= 5280) {
    return { mul: MI_PER_M, unit: "mi" };
  }
  const one = convert(1, kind, system, accelDisplay);
  return { mul: one.value, unit: one.unit };
}
