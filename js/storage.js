/** Local session store. IndexedDB when it works, memory if the browser blocks it. */

const DB_NAME = "motion-logger";
const STORE = "sessions";
const MAX_SESSIONS = 8;

let memory = [];
let dbPromise = null;
let useMemory = false;

function openDb() {
  if (useMemory) return Promise.resolve(null);
  if (dbPromise) return dbPromise;
  dbPromise = new Promise((resolve, reject) => {
    if (typeof indexedDB === "undefined") {
      useMemory = true;
      resolve(null);
      return;
    }
    const req = indexedDB.open(DB_NAME, 1);
    req.onupgradeneeded = () => {
      const db = req.result;
      if (!db.objectStoreNames.contains(STORE)) {
        db.createObjectStore(STORE, { keyPath: "id" });
      }
    };
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  }).catch(() => {
    useMemory = true;
    dbPromise = null;
    return null;
  });
  return dbPromise;
}

function txDone(tx) {
  return new Promise((resolve, reject) => {
    tx.oncomplete = () => resolve();
    tx.onerror = () => reject(tx.error);
    tx.onabort = () => reject(tx.error || new Error("aborted"));
  });
}

export async function listSessions() {
  const db = await openDb();
  if (!db) return memory.slice().sort((a, b) => b.startedAt - a.startedAt);
  const tx = db.transaction(STORE, "readonly");
  const req = tx.objectStore(STORE).getAll();
  const rows = await new Promise((resolve, reject) => {
    req.onsuccess = () => resolve(req.result || []);
    req.onerror = () => reject(req.error);
  });
  rows.sort((a, b) => b.startedAt - a.startedAt);
  return rows;
}

export async function getSession(id) {
  const db = await openDb();
  if (!db) return memory.find((s) => s.id === id) || null;
  const tx = db.transaction(STORE, "readonly");
  const req = tx.objectStore(STORE).get(id);
  return new Promise((resolve, reject) => {
    req.onsuccess = () => resolve(req.result || null);
    req.onerror = () => reject(req.error);
  });
}

export async function putSession(session) {
  const db = await openDb();
  if (!db) {
    memory = memory.filter((s) => s.id !== session.id);
    memory.push(session);
    memory.sort((a, b) => b.startedAt - a.startedAt);
    const drop = memory.slice(MAX_SESSIONS);
    memory = memory.slice(0, MAX_SESSIONS);
    return { saved: true, memory: true, dropped: drop.map((s) => s.id) };
  }
  const tx = db.transaction(STORE, "readwrite");
  tx.objectStore(STORE).put(session);
  await txDone(tx);
  const all = await listSessions();
  const extra = all.slice(MAX_SESSIONS);
  if (extra.length) {
    const del = db.transaction(STORE, "readwrite");
    for (const row of extra) del.objectStore(STORE).delete(row.id);
    await txDone(del);
  }
  return { saved: true, memory: false, dropped: extra.map((s) => s.id) };
}

export async function deleteSession(id) {
  const db = await openDb();
  if (!db) {
    memory = memory.filter((s) => s.id !== id);
    return;
  }
  const tx = db.transaction(STORE, "readwrite");
  tx.objectStore(STORE).delete(id);
  await txDone(tx);
}

function f64(values) {
  const out = new Float64Array(values.length);
  for (let i = 0; i < values.length; i++) out[i] = values[i];
  return out;
}

function f32(values) {
  const out = new Float32Array(values.length);
  for (let i = 0; i < values.length; i++) {
    const v = values[i];
    out[i] = typeof v === "number" && Number.isFinite(v) ? v : NaN;
  }
  return out;
}

export function packRecording(rec) {
  return {
    id: rec.id,
    startedAt: rec.startedAt,
    endedAt: rec.endedAt,
    source: rec.source,
    wasHidden: !!rec.wasHidden,
    label: rec.label || (rec.source === "demo" ? "Simulated walk" : "Recording"),
    motion: {
      t: f64(rec.t),
      ax: f32(rec.ax),
      ay: f32(rec.ay),
      az: f32(rec.az),
      agx: f32(rec.agx),
      agy: f32(rec.agy),
      agz: f32(rec.agz),
      ra: f32(rec.ra),
      rb: f32(rec.rb),
      rg: f32(rec.rg),
      alpha: f32(rec.alpha),
      beta: f32(rec.beta),
      gamma: f32(rec.gamma),
    },
    gps: rec.gps.map((g) => ({ ...g })),
    settings: rec.settings || { sensorMode: "fused", calibrate: true, zupt: true },
    preview: rec.preview || null,
  };
}

export function sessionToInputs(session) {
  const m = session.motion;
  const n = m.t.length;
  const motion = new Array(n);
  for (let i = 0; i < n; i++) {
    motion[i] = {
      t: m.t[i],
      ax: m.ax[i],
      ay: m.ay[i],
      az: m.az[i],
      agx: m.agx[i],
      agy: m.agy[i],
      agz: m.agz[i],
      ra: m.ra[i],
      rb: m.rb[i],
      rg: m.rg[i],
      alpha: m.alpha[i],
      beta: m.beta[i],
      gamma: m.gamma[i],
    };
  }
  return { motion, gps: session.gps || [] };
}
