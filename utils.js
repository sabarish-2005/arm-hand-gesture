/**
 * utils.js — Mathematical Utility Library
 * Provides core math primitives for the Gesture Robot Simulator.
 * Covers linear algebra, angle conversion, smoothing filters, and performance tools.
 */

const Utils = {

  // ─── Core Math ────────────────────────────────────────────────────────────

  /** Linear interpolation: blends from a to b by factor t ∈ [0,1] */
  lerp: (a, b, t) => a + (b - a) * Math.min(Math.max(t, 0), 1),

  /** Clamp a value within [min, max] */
  clamp: (value, min, max) => Math.min(Math.max(value, min), max),

  /** Convert degrees → radians */
  degToRad: (deg) => deg * (Math.PI / 180),

  /** Convert radians → degrees */
  radToDeg: (rad) => rad * (180 / Math.PI),

  /**
   * Map a value from input range [inMin, inMax] → output range [outMin, outMax]
   * Clamped so the output never exceeds the target range.
   */
  mapRange: (value, inMin, inMax, outMin, outMax) => {
    const t = (value - inMin) / (inMax - inMin);
    const mapped = outMin + t * (outMax - outMin);
    return Utils.clamp(mapped, Math.min(outMin, outMax), Math.max(outMin, outMax));
  },

  // ─── Vector Math ──────────────────────────────────────────────────────────

  /** Euclidean distance between two 2D points */
  distance2D: (p1, p2) => {
    const dx = p2.x - p1.x, dy = p2.y - p1.y;
    return Math.sqrt(dx * dx + dy * dy);
  },

  /** Euclidean distance between two 3D points (z optional) */
  distance3D: (p1, p2) => {
    const dx = p2.x - p1.x;
    const dy = p2.y - p1.y;
    const dz = (p2.z || 0) - (p1.z || 0);
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  },

  /** Return unit vector in same direction as v */
  normalize: (v) => {
    const mag = Math.sqrt(
      v.x * v.x + v.y * v.y + ((v.z || 0) * (v.z || 0))
    );
    if (mag < 1e-9) return { x: 0, y: 1, z: 0 };
    return { x: v.x / mag, y: v.y / mag, z: (v.z || 0) / mag };
  },

  /** Dot product of two 2D/3D vectors */
  dot: (v1, v2) =>
    v1.x * v2.x + v1.y * v2.y + ((v1.z || 0) * (v2.z || 0)),

  /**
   * Angle (radians) between two vectors.
   * Uses clamped dot product to guard against floating-point drift above ±1.
   */
  angleBetween: (v1, v2) => {
    const n1 = Utils.normalize(v1);
    const n2 = Utils.normalize(v2);
    return Math.acos(Utils.clamp(Utils.dot(n1, n2), -1, 1));
  },

  // ─── Signal Smoothing ─────────────────────────────────────────────────────

  /**
   * Exponential Moving Average (EMA):
   *   output = current + α * (target - current)
   * Alpha near 0 → very smooth (sluggish), near 1 → very responsive (noisy).
   */
  ema: (current, target, alpha) => current + alpha * (target - current),

  /**
   * Create a scalar temporal low-pass filter (sliding window average).
   * Reduces high-frequency noise in continuous numeric data (joint angles, positions).
   */
  createTemporalFilter: (windowSize = 6) => {
    const buffer = [];
    return {
      push(val) {
        buffer.push(val);
        if (buffer.length > windowSize) buffer.shift();
        return buffer.reduce((s, v) => s + v, 0) / buffer.length;
      },
      reset() { buffer.length = 0; },
      raw() { return buffer.length ? buffer[buffer.length - 1] : 0; }
    };
  },

  /**
   * Create a gesture majority-vote buffer.
   * Prevents transient mis-classifications from causing jitter on the robot arm.
   * Returns the DOMINANT gesture over the last N frames.
   */
  createGestureBuffer: (windowSize = 8) => {
    const buffer = [];
    return {
      push(gesture) {
        buffer.push(gesture);
        if (buffer.length > windowSize) buffer.shift();
        // Majority vote
        const counts = {};
        let maxCount = 0, dominant = gesture;
        buffer.forEach(g => {
          counts[g] = (counts[g] || 0) + 1;
          if (counts[g] > maxCount) { maxCount = counts[g]; dominant = g; }
        });
        return dominant;
      },
      reset() { buffer.length = 0; },
      latest() { return buffer.length ? buffer[buffer.length - 1] : 'NONE'; }
    };
  },

  // ─── Angle Utilities ──────────────────────────────────────────────────────

  /** Wrap angle to [-π, π] — prevents joint flipping through zero */
  wrapAngle: (angle) => {
    while (angle > Math.PI)  angle -= 2 * Math.PI;
    while (angle < -Math.PI) angle += 2 * Math.PI;
    return angle;
  },

  /** Format radian angle as a human-readable degree string */
  formatAngle: (rad) => `${(rad * 180 / Math.PI).toFixed(1)}°`,

  // ─── Performance Tools ────────────────────────────────────────────────────

  /** Create a real-time FPS counter (updates once per second) */
  createFPSCounter: () => {
    let frames = 0, lastTime = performance.now(), fps = 0;
    return {
      tick() {
        frames++;
        const now = performance.now();
        if (now - lastTime >= 1000) {
          fps = frames; frames = 0; lastTime = now;
        }
        return fps;
      },
      get() { return fps; }
    };
  },

  // ─── DOM Helpers ──────────────────────────────────────────────────────────

  /** Safely query an element, throw if not found */
  $: (selector) => {
    const el = document.querySelector(selector);
    if (!el) throw new Error(`Element not found: ${selector}`);
    return el;
  }
};
