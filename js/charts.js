/** Small canvas time-series charts. No external plotting library. */

function cssVar(name, fallback) {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}

function setup(canvas) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth || 320;
  const h = canvas.clientHeight || 200;
  const bw = Math.max(1, Math.round(w * dpr));
  const bh = Math.max(1, Math.round(h * dpr));
  if (canvas.width !== bw || canvas.height !== bh) {
    canvas.width = bw;
    canvas.height = bh;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

function bounds(series) {
  let xmin = Infinity;
  let xmax = -Infinity;
  let ymin = Infinity;
  let ymax = -Infinity;
  for (const s of series) {
    const n = Math.min(s.x.length, s.y.length);
    for (let i = 0; i < n; i++) {
      const x = s.x[i];
      const y = s.y[i];
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      if (x < xmin) xmin = x;
      if (x > xmax) xmax = x;
      if (y < ymin) ymin = y;
      if (y > ymax) ymax = y;
    }
  }
  if (!Number.isFinite(xmin)) return { xmin: 0, xmax: 1, ymin: -1, ymax: 1 };
  if (xmax - xmin < 1e-6) xmax = xmin + 1;
  if (ymax - ymin < 1e-6) {
    ymin -= 1;
    ymax += 1;
  }
  const yPad = (ymax - ymin) * 0.08;
  return { xmin, xmax, ymin: ymin - yPad, ymax: ymax + yPad };
}

function niceTicks(min, max, count) {
  const span = max - min || 1;
  const step0 = span / count;
  const mag = 10 ** Math.floor(Math.log10(step0));
  const err = step0 / mag;
  const step = err >= 7.5 ? 10 * mag : err >= 3.5 ? 5 * mag : err >= 1.5 ? 2 * mag : mag;
  const start = Math.ceil(min / step) * step;
  const ticks = [];
  for (let v = start; v <= max + step * 0.01; v += step) {
    ticks.push(v);
    if (ticks.length > 8) break;
  }
  return ticks;
}

function formatTick(v) {
  const a = Math.abs(v);
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  if (a >= 1) return v.toFixed(2);
  return v.toFixed(2);
}

export function mountChart(canvas, readout) {
  let spec = null;
  let cursorX = null;

  function nearest(xVal) {
    if (!spec) return null;
    let best = null;
    let bestD = Infinity;
    for (const s of spec.series) {
      const n = Math.min(s.x.length, s.y.length);
      if (!n) continue;
      let lo = 0;
      let hi = n - 1;
      while (lo < hi) {
        const mid = (lo + hi) >> 1;
        if (s.x[mid] < xVal) lo = mid + 1;
        else hi = mid;
      }
      const cands = [lo, Math.max(0, lo - 1)];
      for (const i of cands) {
        const d = Math.abs(s.x[i] - xVal);
        if (d < bestD) {
          bestD = d;
          best = i;
        }
      }
    }
    return best;
  }

  function draw() {
    const { ctx, w, h } = setup(canvas);
    ctx.clearRect(0, 0, w, h);
    if (!spec || !spec.series.length) return;
    const padL = 46;
    const padR = 12;
    const padT = 12;
    const padB = 26;
    const b = bounds(spec.series);
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const xOf = (x) => padL + ((x - b.xmin) / (b.xmax - b.xmin)) * plotW;
    const yOf = (y) => padT + (1 - (y - b.ymin) / (b.ymax - b.ymin)) * plotH;

    ctx.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.lineWidth = 1;
    ctx.strokeStyle = cssVar("--line", "rgba(255,255,255,0.08)");
    ctx.fillStyle = cssVar("--muted", "#93a0b4");
    const yTicks = niceTicks(b.ymin, b.ymax, 4);
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const tick of yTicks) {
      const y = yOf(tick);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(formatTick(tick), padL - 6, y);
    }
    const xTicks = niceTicks(b.xmin, b.xmax, 4);
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const tick of xTicks) {
      const x = xOf(tick);
      ctx.fillText(formatTick(tick), x, h - padB + 8);
    }
    ctx.textAlign = "left";
    ctx.fillText(spec.xLabel || "s", w - padR - 8, h - padB + 8);

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();
    for (const s of spec.series) {
      ctx.beginPath();
      let started = false;
      const n = Math.min(s.x.length, s.y.length);
      for (let i = 0; i < n; i++) {
        const x = s.x[i];
        const y = s.y[i];
        if (!Number.isFinite(x) || !Number.isFinite(y)) {
          started = false;
          continue;
        }
        const px = xOf(x);
        const py = yOf(y);
        if (!started) {
          ctx.moveTo(px, py);
          started = true;
        } else ctx.lineTo(px, py);
      }
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.75;
      ctx.stroke();
    }
    if (cursorX != null) {
      const x = xOf(cursorX);
      ctx.strokeStyle = "rgba(232,238,246,0.45)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();
    }
    ctx.restore();
  }

  function setCursorFromEvent(ev) {
    if (!spec) return;
    const rect = canvas.getBoundingClientRect();
    const px = ev.clientX - rect.left;
    const padL = 46;
    const padR = 12;
    const plotW = Math.max(10, rect.width - padL - padR);
    const b = bounds(spec.series);
    const u = Math.min(1, Math.max(0, (px - padL) / plotW));
    cursorX = b.xmin + u * (b.xmax - b.xmin);
    const i = nearest(cursorX);
    if (readout && i != null) {
      const parts = spec.series.map((s) => {
        const y = s.y[Math.min(i, s.y.length - 1)];
        const shown = Number.isFinite(y) ? y.toFixed(2) : "—";
        return `${s.name} ${shown}`;
      });
      const t = spec.series[0].x[Math.min(i, spec.series[0].x.length - 1)];
      readout.textContent = `t ${Number.isFinite(t) ? t.toFixed(2) : "—"} s · ${parts.join("  ·  ")} ${spec.yUnit || ""}`;
    }
    draw();
  }

  canvas.addEventListener("pointerdown", (ev) => {
    canvas.setPointerCapture(ev.pointerId);
    setCursorFromEvent(ev);
  });
  canvas.addEventListener("pointermove", (ev) => {
    if (ev.pressure === 0 && ev.buttons === 0 && ev.pointerType === "mouse") {
      setCursorFromEvent(ev);
      return;
    }
    if (canvas.hasPointerCapture(ev.pointerId)) setCursorFromEvent(ev);
  });
  canvas.addEventListener("pointerup", () => {
    cursorX = null;
    if (readout) readout.textContent = "Drag across the chart to read a sample.";
    draw();
  });
  canvas.addEventListener("pointerleave", () => {
    if (cursorX == null) return;
    cursorX = null;
    if (readout) readout.textContent = "Drag across the chart to read a sample.";
    draw();
  });

  return {
    setSpec(next) {
      spec = next;
      cursorX = null;
      if (readout) readout.textContent = "Drag across the chart to read a sample.";
      draw();
    },
    resize() {
      draw();
    },
  };
}

/** Stride down to maxPoints. Position traces stay smooth; peaks are dense enough at 50 Hz. */
export function stride(x, y, maxPoints) {
  const n = Math.min(x.length, y.length);
  if (n <= maxPoints) return { x, y };
  const step = Math.ceil(n / maxPoints);
  const xs = [];
  const ys = [];
  for (let i = 0; i < n; i += step) {
    xs.push(x[i]);
    ys.push(y[i]);
  }
  if ((n - 1) % step !== 0) {
    xs.push(x[n - 1]);
    ys.push(y[n - 1]);
  }
  return { x: xs, y: ys };
}
