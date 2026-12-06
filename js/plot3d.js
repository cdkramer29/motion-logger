/** Touch-orbit view of the East / North / Up path. No third-party 3D library. */

function clamp(v, a, b) {
  return Math.max(a, Math.min(b, v));
}

function setup(canvas) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth || 320;
  const h = canvas.clientHeight || 320;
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

function niceStep(span) {
  const target = span / 6 || 1;
  const mag = 10 ** Math.floor(Math.log10(target));
  const err = target / mag;
  if (err >= 7.5) return 10 * mag;
  if (err >= 3.5) return 5 * mag;
  if (err >= 1.5) return 2 * mag;
  return mag;
}

export function mountPlot(canvas) {
  const cam = { az: -0.85, el: 0.62, dist: 40, minDist: 2, maxDist: 4000 };
  let pts = [];
  let scale = 1;
  let unit = "m";
  const pointers = new Map();

  function fit() {
    if (!pts.length) return;
    let minE = Infinity, maxE = -Infinity, minN = Infinity, maxN = -Infinity, minU = Infinity, maxU = -Infinity;
    for (const p of pts) {
      if (p[0] < minE) minE = p[0];
      if (p[0] > maxE) maxE = p[0];
      if (p[1] < minN) minN = p[1];
      if (p[1] > maxN) maxN = p[1];
      if (p[2] < minU) minU = p[2];
      if (p[2] > maxU) maxU = p[2];
    }
    const span = Math.max(maxE - minE, maxN - minN, maxU - minU, 1);
    cam.target = [(minE + maxE) / 2, (minN + maxN) / 2, (minU + maxU) / 2];
    cam.dist = span * 2.15;
    cam.minDist = span * 0.35;
    cam.maxDist = span * 14;
    cam.bbox = { minE, maxE, minN, maxN, minU, maxU, span };
  }

  function basis() {
    const ce = Math.cos(cam.el);
    const se = Math.sin(cam.el);
    const ca = Math.cos(cam.az);
    const sa = Math.sin(cam.az);
    const eye = [cam.dist * ce * sa, cam.dist * ce * ca, cam.dist * se];
    const elen = Math.hypot(eye[0], eye[1], eye[2]) || 1;
    const fwd = [-eye[0] / elen, -eye[1] / elen, -eye[2] / elen];
    // right = forward × world up (0,0,1) = (fwd_y, -fwd_x, 0)
    let rx = fwd[1];
    let ry = -fwd[0];
    let rz = 0;
    let rl = Math.hypot(rx, ry, rz);
    if (rl < 1e-6) {
      rx = 1; ry = 0; rz = 0; rl = 1;
    }
    rx /= rl; ry /= rl; rz /= rl;
    // up = right × fwd
    const ux = ry * fwd[2] - rz * fwd[1];
    const uy = rz * fwd[0] - rx * fwd[2];
    const uz = rx * fwd[1] - ry * fwd[0];
    return { eye, fwd, right: [rx, ry, rz], up: [ux, uy, uz] };
  }

  function project(p, camBasis, w, h) {
    const x = p[0] - cam.target[0] - camBasis.eye[0];
    const y = p[1] - cam.target[1] - camBasis.eye[1];
    const z = p[2] - cam.target[2] - camBasis.eye[2];
    const cx = x * camBasis.right[0] + y * camBasis.right[1] + z * camBasis.right[2];
    const cy = x * camBasis.up[0] + y * camBasis.up[1] + z * camBasis.up[2];
    const cz = x * camBasis.fwd[0] + y * camBasis.fwd[1] + z * camBasis.fwd[2];
    if (cz < 0.05) return null;
    const focal = w * 0.92;
    return [w / 2 + (cx * focal) / cz, h / 2 - (cy * focal) / cz, cz];
  }

  function draw() {
    const { ctx, w, h } = setup(canvas);
    ctx.clearRect(0, 0, w, h);
    const g = ctx.createLinearGradient(0, 0, 0, h);
    g.addColorStop(0, "#121922");
    g.addColorStop(1, "#0c1016");
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, w, h);
    if (!pts.length || !cam.target) {
      ctx.fillStyle = "#93a0b4";
      ctx.font = "13px -apple-system, sans-serif";
      ctx.fillText("No path yet", 16, 28);
      return;
    }
    const b = basis();
    const box = cam.bbox;
    const step = niceStep(box.span);
    const z0 = box.minU;

    ctx.lineWidth = 1;
    ctx.strokeStyle = "rgba(255,255,255,0.06)";
    ctx.beginPath();
    const e0 = Math.floor(box.minE / step) * step - step;
    const e1 = Math.ceil(box.maxE / step) * step + step;
    const n0 = Math.floor(box.minN / step) * step - step;
    const n1 = Math.ceil(box.maxN / step) * step + step;
    for (let e = e0; e <= e1 + step * 0.01; e += step) {
      const a = project([e, n0, z0], b, w, h);
      const c = project([e, n1, z0], b, w, h);
      if (!a || !c) continue;
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(c[0], c[1]);
    }
    for (let n = n0; n <= n1 + step * 0.01; n += step) {
      const a = project([e0, n, z0], b, w, h);
      const c = project([e1, n, z0], b, w, h);
      if (!a || !c) continue;
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(c[0], c[1]);
    }
    ctx.stroke();

    // Shadow of the path on the ground plane.
    ctx.beginPath();
    ctx.strokeStyle = "rgba(232,238,246,0.18)";
    ctx.lineWidth = 1.25;
    let moved = false;
    for (const p of pts) {
      const q = project([p[0], p[1], z0], b, w, h);
      if (!q) { moved = false; continue; }
      if (!moved) { ctx.moveTo(q[0], q[1]); moved = true; }
      else ctx.lineTo(q[0], q[1]);
    }
    ctx.stroke();

    const nPts = pts.length;
    for (let i = 1; i < nPts; i++) {
      const a = project(pts[i - 1], b, w, h);
      const c = project(pts[i], b, w, h);
      if (!a || !c) continue;
      const u = i / (nPts - 1);
      const r = Math.round(61 + (240 - 61) * u);
      const gch = Math.round(220 + (193 - 220) * u);
      const bl = Math.round(151 + (78 - 151) * u);
      ctx.strokeStyle = `rgb(${r},${gch},${bl})`;
      ctx.lineWidth = 2.25;
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.stroke();
    }

    const len = Math.max(box.span * 0.34, step);
    const origin = [box.minE, box.minN, box.minU];
    const axes = [
      { dir: [len, 0, 0], color: "#6cb6ff", label: "E" },
      { dir: [0, len, 0], color: "#3ddc97", label: "N" },
      { dir: [0, 0, len], color: "#f0c14e", label: "U" },
    ];
    ctx.font = "12px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    for (const ax of axes) {
      const a = project(origin, b, w, h);
      const c = project([origin[0] + ax.dir[0], origin[1] + ax.dir[1], origin[2] + ax.dir[2]], b, w, h);
      if (!a || !c) continue;
      ctx.strokeStyle = ax.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.stroke();
      ctx.fillStyle = ax.color;
      ctx.fillText(ax.label, c[0] + 4, c[1]);
    }

    const start = project(pts[0], b, w, h);
    const end = project(pts[pts.length - 1], b, w, h);
    if (start) {
      ctx.fillStyle = "#6cb6ff";
      ctx.beginPath();
      ctx.arc(start[0], start[1], 4, 0, Math.PI * 2);
      ctx.fill();
    }
    if (end) {
      ctx.fillStyle = "#f0c14e";
      ctx.beginPath();
      ctx.arc(end[0], end[1], 5, 0, Math.PI * 2);
      ctx.fill();
    }

    ctx.fillStyle = "rgba(147,160,180,0.95)";
    ctx.font = "11px -apple-system, BlinkMacSystemFont, sans-serif";
    ctx.textAlign = "left";
    ctx.fillText(`East / North / Up · ${unit}`, 12, h - 14);
  }

  function panBy(dx, dy) {
    const b = basis();
    const { w } = setup(canvas);
    const focal = (w || 320) * 0.92;
    const k = cam.dist / focal;
    cam.target[0] -= (b.right[0] * dx + b.up[0] * -dy) * k;
    cam.target[1] -= (b.right[1] * dx + b.up[1] * -dy) * k;
    cam.target[2] -= (b.right[2] * dx + b.up[2] * -dy) * k;
  }

  canvas.addEventListener("pointerdown", (ev) => {
    canvas.setPointerCapture(ev.pointerId);
    pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
  });
  canvas.addEventListener("pointermove", (ev) => {
    const prev = pointers.get(ev.pointerId);
    if (!prev) return;
    const dx = ev.clientX - prev.x;
    const dy = ev.clientY - prev.y;
    prev.x = ev.clientX;
    prev.y = ev.clientY;
    if (pointers.size >= 2) {
      const all = [...pointers.values()];
      const dist = Math.hypot(all[0].x - all[1].x, all[0].y - all[1].y);
      if (cam.pinchDist) {
        const ratio = cam.pinchDist / Math.max(20, dist);
        cam.dist = clamp(cam.dist * ratio, cam.minDist, cam.maxDist);
      }
      cam.pinchDist = dist;
      const mx = (all[0].x + all[1].x) / 2;
      const my = (all[0].y + all[1].y) / 2;
      if (cam.pinchMid) panBy(mx - cam.pinchMid[0], my - cam.pinchMid[1]);
      cam.pinchMid = [mx, my];
    } else {
      cam.az -= dx * 0.0075;
      cam.el = clamp(cam.el + dy * 0.0065, 0.12, 1.35);
    }
    draw();
  });
  function endPointer(ev) {
    pointers.delete(ev.pointerId);
    if (pointers.size < 2) {
      cam.pinchDist = 0;
      cam.pinchMid = null;
    }
  }
  canvas.addEventListener("pointerup", endPointer);
  canvas.addEventListener("pointercancel", endPointer);
  canvas.addEventListener(
    "wheel",
    (ev) => {
      ev.preventDefault();
      cam.dist = clamp(cam.dist * Math.exp(ev.deltaY * 0.0012), cam.minDist, cam.maxDist);
      draw();
    },
    { passive: false },
  );

  return {
    setData(east, north, up, displayScale, displayUnit) {
      scale = displayScale || 1;
      unit = displayUnit || "m";
      const n = Math.min(east.length, north.length, up.length);
      const step = Math.max(1, Math.ceil(n / 1600));
      pts = [];
      for (let i = 0; i < n; i += step) {
        pts.push([east[i] * scale, north[i] * scale, up[i] * scale]);
      }
      if (n && (n - 1) % step !== 0) {
        pts.push([east[n - 1] * scale, north[n - 1] * scale, up[n - 1] * scale]);
      }
      cam.az = -0.85;
      cam.el = 0.62;
      fit();
      draw();
    },
    resize() {
      draw();
    },
    reset() {
      fit();
      cam.az = -0.85;
      cam.el = 0.62;
      draw();
    },
  };
}
