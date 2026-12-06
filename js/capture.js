/**
 * Turns a stream of sensor samples into a log whose t=0 is the start of the
 * accepted calibration window.
 *
 * Samples before SETTLE_SECONDS are dropped (the tap). The next
 * CALIBRATION_SECONDS are the bias window. If that window exceeds
 * STATIONARY_LIMITS, it is dropped and the window starts over, up to
 * MAX_CAL_RESTARTS times. After that the window is kept and fusion reports
 * that the phone was not still.
 */

import {
  CALIBRATION_SECONDS,
  MAX_CAL_RESTARTS,
  SETTLE_SECONDS,
  STATIONARY_LIMITS,
  assessStationary,
} from "./fusion.js";

const EARLY_SECONDS = 0.4;

export class CaptureSession {
  constructor(options = {}) {
    this.settleSeconds = options.settleSeconds ?? SETTLE_SECONDS;
    this.calibrationSeconds = options.calibrationSeconds ?? CALIBRATION_SECONDS;
    this.maxRestarts = options.maxRestarts ?? MAX_CAL_RESTARTS;
    this.onSample = options.onSample || (() => {});
    this.onGps = options.onGps || (() => {});
    this.immediate = options.calibrate === false;
    this.phase = this.immediate ? "logging" : "settling";
    this.loggingOrigin = this.immediate ? 0 : null;
    this.restarts = 0;
    this.forced = false;
    this.movement = false;
    this.window = [];
    this.gpsWindow = [];
    this.windowOrigin = null;
    this.discarded = 0;
    this.now = 0;
  }

  status() {
    let elapsed = 0;
    let duration = this.settleSeconds;
    if (this.phase === "settling") {
      elapsed = Math.min(Math.max(this.now, 0), this.settleSeconds);
      duration = this.settleSeconds;
    } else if (this.phase === "calibrating") {
      const origin = this.windowOrigin ?? this.now;
      elapsed = Math.max(0, Math.min(this.calibrationSeconds, this.now - origin));
      duration = this.calibrationSeconds;
    } else {
      elapsed = Math.max(0, this.now - (this.loggingOrigin ?? this.now));
      duration = null;
    }
    const progress = duration ? Math.max(0, Math.min(1, elapsed / duration)) : 1;
    return {
      phase: this.phase,
      movement: this.movement && this.phase === "calibrating",
      restarts: this.restarts,
      forced: this.forced,
      elapsed,
      duration,
      progress,
      remaining: duration ? Math.max(0, duration - elapsed) : 0,
      discarded: this.discarded,
      loggingOrigin: this.loggingOrigin,
      windowSamples: this.window.length,
    };
  }

  advance(t) {
    if (this.immediate) {
      if (Number.isFinite(t)) this.now = Math.max(this.now, t);
      return this.status();
    }
    if (!Number.isFinite(t)) return this.status();
    this.now = Math.max(this.now, t);
    this.openSettle();
    let guard = 0;
    while (
      this.phase === "calibrating" &&
      this.windowOrigin != null &&
      this.now >= this.windowOrigin + this.calibrationSeconds - 1e-9 &&
      guard++ < this.maxRestarts + 2
    ) {
      this.finishWindow(this.windowOrigin + this.calibrationSeconds);
    }
    return this.status();
  }

  ingestMotion(sample) {
    if (!sample || !Number.isFinite(sample.t)) return this.status();
    if (this.immediate) {
      this.now = Math.max(this.now, sample.t);
      this.emitMotion(sample);
      return this.status();
    }
    this.now = Math.max(this.now, sample.t);
    this.openSettle();
    if (this.phase === "settling" || sample.t < this.settleSeconds) {
      this.discarded++;
      return this.status();
    }
    if (this.phase === "calibrating") {
      if (this.windowOrigin == null || sample.t < this.windowOrigin) {
        this.discarded++;
        return this.status();
      }
      const end = this.windowOrigin + this.calibrationSeconds;
      if (sample.t <= end + 1e-9) {
        this.window.push(sample);
        if (this.considerEarlyRestart()) return this.status();
      }
      if (
        this.phase === "calibrating" &&
        this.windowOrigin != null &&
        sample.t >= this.windowOrigin + this.calibrationSeconds - 1e-9
      ) {
        this.finishWindow(this.windowOrigin + this.calibrationSeconds);
      }
      if (this.phase === "logging" && sample.t > this.loggingOrigin + this.calibrationSeconds + 1e-6) {
        this.emitMotion(sample);
      }
      return this.status();
    }
    this.emitMotion(sample);
    return this.status();
  }

  ingestGps(fix) {
    if (!fix || !Number.isFinite(fix.t)) return this.status();
    if (this.immediate) {
      this.now = Math.max(this.now, fix.t);
      this.emitGps(fix);
      return this.status();
    }
    this.now = Math.max(this.now, fix.t);
    this.openSettle();
    if (this.phase === "calibrating" && this.windowOrigin != null && fix.t >= this.windowOrigin + this.calibrationSeconds - 1e-9) {
      this.finishWindow(this.windowOrigin + this.calibrationSeconds);
    }
    if (this.phase === "logging") {
      this.emitGps(fix);
      return this.status();
    }
    if (this.phase === "calibrating" && this.windowOrigin != null && fix.t >= this.windowOrigin) {
      this.gpsWindow.push(fix);
    }
    return this.status();
  }

  openSettle() {
    if (this.phase === "settling" && this.now >= this.settleSeconds) {
      this.phase = "calibrating";
      this.windowOrigin = this.settleSeconds;
      this.window = [];
      this.gpsWindow = [];
      this.movement = false;
    }
  }

  /** @returns {boolean} true when the window was discarded and started over */
  considerEarlyRestart() {
    if (this.forced || this.phase !== "calibrating" || this.window.length < STATIONARY_LIMITS.minSamples) return false;
    const dur = this.window[this.window.length - 1].t - this.windowOrigin;
    if (dur < EARLY_SECONDS) return false;
    const status = assessStationary(this.window);
    if (status.stationary) {
      this.movement = false;
      return false;
    }
    if (!status.exceeds) return false;
    if (this.restarts >= this.maxRestarts) {
      this.forced = true;
      this.movement = true;
      return false;
    }
    this.restartAt(this.window[this.window.length - 1].t);
    return true;
  }

  restartAt(t) {
    this.restarts += 1;
    this.discarded += this.window.length;
    this.window = [];
    this.gpsWindow = [];
    this.windowOrigin = t;
    this.movement = true;
  }

  finishWindow(endT) {
    if (this.phase !== "calibrating") return;
    const status = assessStationary(this.window);
    if (!status.stationary && !this.forced) {
      if (this.window.length >= STATIONARY_LIMITS.minSamples && this.restarts < this.maxRestarts) {
        this.restartAt(endT);
        return;
      }
      if (this.window.length >= STATIONARY_LIMITS.minSamples) this.forced = true;
    }
    this.loggingOrigin = this.windowOrigin ?? this.settleSeconds;
    for (const sample of this.window) this.emitMotion(sample);
    for (const fix of this.gpsWindow) this.emitGps(fix);
    this.window = [];
    this.gpsWindow = [];
    this.phase = "logging";
    this.movement = false;
  }

  emitMotion(sample) {
    this.onSample({ ...sample, t: sample.t - this.loggingOrigin });
  }

  emitGps(fix) {
    this.onGps({ ...fix, t: fix.t - this.loggingOrigin });
  }
}
