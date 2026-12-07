/** CSV and JSON exporters. Numbers stay in SI so a spreadsheet is unambiguous. */

function cell(value) {
  if (typeof value === "number") {
    if (!Number.isFinite(value)) return "";
    return String(Math.round(value * 1e6) / 1e6);
  }
  if (value == null) return "";
  const s = String(value);
  if (/[",\n]/.test(s)) return `"${s.replace(/"/g, '""')}"`;
  return s;
}

function at(arr, i) {
  if (!arr || i >= arr.length) return NaN;
  const v = arr[i];
  return typeof v === "number" ? v : NaN;
}

export function buildCsv(session, track) {
  const header = [
    "time_s",
    "ax_mps2",
    "ay_mps2",
    "az_mps2",
    "agx_mps2",
    "agy_mps2",
    "agz_mps2",
    "gyro_alpha_dps",
    "gyro_beta_dps",
    "gyro_gamma_dps",
    "alpha_deg",
    "beta_deg",
    "gamma_deg",
    "lat",
    "lon",
    "alt_m",
    "speed_mps",
    "heading_deg",
    "h_accuracy_m",
    "v_accuracy_m",
    "east_m",
    "north_m",
    "up_m",
    "ve_mps",
    "vn_mps",
    "vu_mps",
    "ae_mps2",
    "an_mps2",
    "au_mps2",
  ];
  const m = session.motion;
  const n = m.t.length;
  const gps = (session.gps || []).slice().sort((a, b) => a.t - b.t);
  let gi = 0;
  const lines = [header.join(",")];
  for (let i = 0; i < n; i++) {
    const t = m.t[i];
    let fix = null;
    while (gi < gps.length && gps[gi].t < t - 0.03) gi++;
    if (gi < gps.length && Math.abs(gps[gi].t - t) <= 0.03) fix = gps[gi];
    const row = [
      t,
      at(m.ax, i),
      at(m.ay, i),
      at(m.az, i),
      at(m.agx, i),
      at(m.agy, i),
      at(m.agz, i),
      at(m.ra, i),
      at(m.rb, i),
      at(m.rg, i),
      at(m.alpha, i),
      at(m.beta, i),
      at(m.gamma, i),
      fix ? fix.lat : "",
      fix ? fix.lon : "",
      fix ? fix.alt : "",
      fix ? fix.speed : "",
      fix ? fix.heading : "",
      fix ? fix.accuracy : "",
      fix ? fix.altitudeAccuracy : "",
      track ? at(track.east, i) : "",
      track ? at(track.north, i) : "",
      track ? at(track.up, i) : "",
      track ? at(track.ve, i) : "",
      track ? at(track.vn, i) : "",
      track ? at(track.vu, i) : "",
      track ? at(track.ae, i) : "",
      track ? at(track.an, i) : "",
      track ? at(track.au, i) : "",
    ];
    lines.push(row.map(cell).join(","));
  }
  return lines.join("\n") + "\n";
}

export function buildJson(session, track) {
  const m = session.motion;
  const n = m.t.length;
  const motion = new Array(n);
  for (let i = 0; i < n; i++) {
    motion[i] = {
      t: m.t[i],
      lin: [at(m.ax, i), at(m.ay, i), at(m.az, i)],
      raw: [at(m.agx, i), at(m.agy, i), at(m.agz, i)],
      gyroDps: [at(m.ra, i), at(m.rb, i), at(m.rg, i)],
      orientationDeg: [at(m.alpha, i), at(m.beta, i), at(m.gamma, i)],
    };
  }
  const fused = [];
  if (track) {
    for (let i = 0; i < track.t.length; i++) {
      fused.push({
        t: track.t[i],
        east: track.east[i],
        north: track.north[i],
        up: track.up[i],
        ve: track.ve[i],
        vn: track.vn[i],
        vu: track.vu[i],
        ae: track.ae[i],
        an: track.an[i],
        au: track.au[i],
      });
    }
  }
  return JSON.stringify(
    {
      id: session.id,
      startedAt: new Date(session.startedAt).toISOString(),
      endedAt: new Date(session.endedAt).toISOString(),
      source: session.source,
      wasHidden: !!session.wasHidden,
      origin: track?.origin ?? null,
      mode: track?.mode ?? null,
      calibration: track?.calibration ?? null,
      summary: track?.summary ?? session.preview ?? null,
      settings: session.settings || null,
      zuptEnabled: track?.zuptEnabled ?? null,
      stillFraction: track?.stillFraction ?? null,
      caveats: track?.caveats ?? [],
      gps: session.gps || [],
      motion,
      fused,
      unitsNote:
        "SI units: metres, m/s, m/s², degrees. east/north/up is a local tangent frame. Gyro is deg/s in alpha, beta, gamma order.",
    },
    null,
    2,
  );
}

export function fileStamp(epochMs) {
  const d = new Date(epochMs);
  const p = (n) => String(n).padStart(2, "0");
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}
