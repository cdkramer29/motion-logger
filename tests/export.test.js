import assert from "node:assert/strict";
import test from "node:test";
import { buildCsv, buildJson } from "../js/export.js";
import { computeTrack } from "../js/fusion.js";

test("csv and json include fused columns", () => {
  const motion = [];
  for (let i = 0; i <= 20; i++) {
    motion.push({
      t: i * 0.05,
      lin: [0, 0, 0],
      raw: [0, 0, -9.8],
      gyro: [0, 0, 0],
      ori: [0, 0, 0],
    });
  }
  const gps = [
    { t: 0.1, lat: 37.4, lon: -122.08, alt: 10, speed: 0, heading: 0, accuracy: 5, altitudeAccuracy: 8 },
  ];
  const track = computeTrack(motion, gps, { calibrationSeconds: 0.4 });
  const session = {
    id: "test",
    startedAt: Date.UTC(2026, 0, 2, 3, 4, 5),
    endedAt: Date.UTC(2026, 0, 2, 3, 5, 5),
    source: "demo",
    wasHidden: false,
    motion: {
      t: Float64Array.from(motion.map((s) => s.t)),
      ax: Float32Array.from(motion.map((s) => s.lin[0])),
      ay: Float32Array.from(motion.map((s) => s.lin[1])),
      az: Float32Array.from(motion.map((s) => s.lin[2])),
      agx: Float32Array.from(motion.map((s) => s.raw[0])),
      agy: Float32Array.from(motion.map((s) => s.raw[1])),
      agz: Float32Array.from(motion.map((s) => s.raw[2])),
      ra: Float32Array.from(motion.map((s) => s.gyro[0])),
      rb: Float32Array.from(motion.map((s) => s.gyro[1])),
      rg: Float32Array.from(motion.map((s) => s.gyro[2])),
      alpha: Float32Array.from(motion.map((s) => s.ori[0])),
      beta: Float32Array.from(motion.map((s) => s.ori[1])),
      gamma: Float32Array.from(motion.map((s) => s.ori[2])),
    },
    gps,
  };
  const csv = buildCsv(session, track);
  assert.ok(csv.startsWith("time_s,ax_mps2,"));
  assert.ok(csv.includes("east_m"));
  assert.equal(csv.trim().split("\n").length, motion.length + 1);
  assert.ok(csv.includes("37.4"));
  const json = JSON.parse(buildJson(session, track));
  assert.equal(json.motion.length, motion.length);
  assert.equal(json.fused.length, track.t.length);
  assert.equal(json.source, "demo");
  assert.ok(json.unitsNote.includes("metres"));
});
