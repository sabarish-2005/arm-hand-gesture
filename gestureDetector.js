/**
 * gestureDetector.js — Hand Landmark Detection & Gesture Classification Engine
 *
 * Pipeline:
 *   webcam frame → MediaPipe Hands → 21 landmarks → Finger State Analyzer
 *                                                  → Gesture Classifier
 *                                                  → Temporal Smoother
 *                                                  → onGestureChange callback
 *
 * MediaPipe landmark indices (per hand):
 *   0  = WRIST
 *   1–4  = THUMB  (CMC, MCP, IP, TIP)
 *   5–8  = INDEX  (MCP, PIP, DIP, TIP)
 *   9–12 = MIDDLE (MCP, PIP, DIP, TIP)
 *   13–16= RING   (MCP, PIP, DIP, TIP)
 *   17–20= PINKY  (MCP, PIP, DIP, TIP)
 */

class GestureDetector {
  /**
   * @param {HTMLVideoElement}  videoEl       – Source video for MediaPipe
   * @param {HTMLCanvasElement} overlayCanvas – Canvas to draw landmarks on
   * @param {Function}          onGestureChange – (gestureResult) => void
   */
  constructor(videoEl, overlayCanvas, onGestureChange) {
    this.video        = videoEl;
    this.canvas       = overlayCanvas;
    this.ctx          = overlayCanvas.getContext('2d');
    this.onGestureChange = onGestureChange || (() => {});

    // MediaPipe Hands instance
    this.hands = null;

    // Smoothing: majority-vote buffer to suppress transient mis-detections.
    // Slightly smaller window keeps control responsive while still stable.
    this.gestureBuffer = Utils.createGestureBuffer(5);

    // Continuous hand-position filters (EMA) for smooth position output
    this.handX = 0.5;   // Normalized [0,1], 0=left edge, 1=right edge
    this.handY = 0.5;   // Normalized [0,1], 0=top, 1=bottom
    this.handZ = 0;     // Approximate depth from MediaPipe

    // Smoothed secondary-hand finger control values (dual-hand mode)
    this.secondaryControl = {
      thumb: 0, index: 0, middle: 0, ring: 0, pinky: 0
    };

    // Body-style two-hand command state
    this.bodyState = {
      rightY: 0.5,
      rightZ: 0,
      leftY: 0.5,
      rightZBaseline: null,
      rightAction: 'HOLD',
      leftAction: 'NONE'
    };
    this.bodyActionSmoother = {
      right: Utils.createGestureBuffer(4),
      left: Utils.createGestureBuffer(4)
    };

    // Current stable gesture (after smoothing)
    this.currentGesture = 'NONE';

    // Raw landmark array (last frame)
    this.lastLandmarks = null;

    // Confidence of current gesture (0–1)
    this.confidence = 0;

    // Gesture display metadata
    this.GESTURE_META = {
      OPEN_PALM:    { icon: '✋', label: 'Open Palm',   color: '#00e5ff', desc: 'Position Control' },
      CLOSED_FIST:  { icon: '✊', label: 'Closed Fist', color: '#ff4455', desc: 'Hold / Stop'       },
      TWO_FINGERS:  { icon: '✌️', label: 'Two Fingers', color: '#ffcc00', desc: 'Grip / Pick'        },
      THREE_FINGERS:{ icon: '🤟', label: 'Three Fingers',color: '#39ff14', desc: 'Smart Pick / Release' },
      FOUR_FINGERS: { icon: '🖖', label: 'Four Fingers', color: '#8bd6ff', desc: 'Strong Grab Assist' },
      THUMB_UP:     { icon: '👍', label: 'Thumb Up',   color: '#ff6600', desc: 'Wrist Rotate'       },
      POINTING:     { icon: '☝️', label: 'Pointing',   color: '#cc88ff', desc: 'Fine Aim Mode'       },
      DUAL_HAND:    { icon: '🖐️', label: 'Dual-Hand',  color: '#00ffd0', desc: 'Finger Joint Control' },
      BODY_GESTURE: { icon: '🤖', label: 'Body Control',color: '#00ff9d', desc: 'R-Hand Move · L-Hand Pick/Place' },
      NONE:         { icon: '—',  label: 'No Hand',    color: '#4a5a7a', desc: 'Awaiting input'      }
    };
  }

  // ─── Initialization ───────────────────────────────────────────────────────

  /**
   * Create and configure the MediaPipe Hands model.
   * Model complexity 1 = balanced (good accuracy, ~30+ FPS on modern hardware).
   */
  async initialize() {
    this.hands = new Hands({
      locateFile: (file) =>
        `https://cdn.jsdelivr.net/npm/@mediapipe/hands/${file}`
    });

    this.hands.setOptions({
      maxNumHands:          2,
      modelComplexity:      1,       // 0=lite, 1=full
      minDetectionConfidence: 0.65,
      minTrackingConfidence:  0.55
    });

    // Register the result callback
    this.hands.onResults((results) => this._onResults(results));

    console.info('[GestureDetector] MediaPipe Hands initialized.');
    return this.hands;
  }

  /**
   * Send a single video frame to the MediaPipe Hands model.
   * Called every frame by CameraManager's loop.
   */
  async processFrame(videoEl) {
    if (this.hands) await this.hands.send({ image: videoEl });
  }

  // ─── MediaPipe Callback ───────────────────────────────────────────────────

  /**
   * Receives landmark results from MediaPipe.
   * Draws landmarks on the overlay canvas, classifies gesture, and fires callbacks.
   *
   * @param {Object} results – MediaPipe Hands results object
   */
  _onResults(results) {
    const { canvas, ctx } = this;

    // ── 1. Clear overlay (video is drawn by CameraManager separately) ─────
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    if (!results.multiHandLandmarks || results.multiHandLandmarks.length === 0) {
      this._updateGesture('NONE', null, 0);
      this._drawNoHandOverlay();
      return;
    }

    // Pick a primary hand for gesture UI + position, and optional secondary hand for finger controls.
    const entries = results.multiHandLandmarks.map((lm, i) => ({
      landmarks: lm,
      handedness: results.multiHandedness?.[i]?.label || (i === 0 ? 'Right' : 'Left')
    }));

    const right = entries.find(e => e.handedness === 'Right');
    const left = entries.find(e => e.handedness === 'Left');

    let primary = right || entries[0];
    let secondary = null;
    let bodyControl = null;

    if (right && left) {
      primary = right;
      bodyControl = this._computeBodyControl(right.landmarks, left.landmarks);
    } else if (entries.length > 1) {
      primary = entries[0];
      secondary = entries[1];
    }

    const landmarks = primary.landmarks;
    const handedness = primary.handedness;
    this.lastLandmarks = landmarks;

    // ── 2. Update smoothed hand position (wrist = landmark 0) ─────────────
    // Mirror X because canvas is flipped
    const wrist = landmarks[0];
    this.handX = Utils.ema(this.handX, 1 - wrist.x, 0.25);
    this.handY = Utils.ema(this.handY, wrist.y, 0.25);
    this.handZ = wrist.z;

    // ── 3. Classify gesture ───────────────────────────────────────────────
    const fingerStates = this._getFingerStates(landmarks, handedness);
    const { gesture, confidence } = this._classifyGesture(fingerStates, landmarks, handedness);
    const stable = this.gestureBuffer.push(gesture);

    // Secondary hand (if present): each finger gives a continuous 0..1 control signal.
    let secondaryControl = null;
    if (!bodyControl && secondary) {
      const raw = this._getFingerControlValues(secondary.landmarks);
      this.secondaryControl.thumb  = Utils.ema(this.secondaryControl.thumb,  raw.thumb,  0.35);
      this.secondaryControl.index  = Utils.ema(this.secondaryControl.index,  raw.index,  0.35);
      this.secondaryControl.middle = Utils.ema(this.secondaryControl.middle, raw.middle, 0.35);
      this.secondaryControl.ring   = Utils.ema(this.secondaryControl.ring,   raw.ring,   0.35);
      this.secondaryControl.pinky  = Utils.ema(this.secondaryControl.pinky,  raw.pinky,  0.35);
      secondaryControl = {
        active: true,
        handedness: secondary.handedness,
        ...this.secondaryControl
      };
    }

    const outputGesture = bodyControl ? 'BODY_GESTURE' : (secondaryControl ? 'DUAL_HAND' : stable);
    const outputConfidence = bodyControl ? 0.95 : confidence;
    this._updateGesture(outputGesture, landmarks, outputConfidence, secondaryControl, stable, bodyControl);

    // ── 4. Draw landmarks & connections ───────────────────────────────────
    this._drawLandmarks(landmarks, fingerStates);
    this._drawGestureHUD(outputGesture, fingerStates);
  }

  /**
   * Build normalized 0..1 extension values for each finger.
   * Higher value = more extended.
   */
  _getFingerControlValues(lm) {
    const WRIST = lm[0];
    const dFromWrist = (pt) => Utils.distance3D(WRIST, pt);
    const extValue = (tipIdx, pipIdx) => {
      const ratio = dFromWrist(lm[tipIdx]) / Math.max(1e-4, dFromWrist(lm[pipIdx]));
      return Utils.clamp((ratio - 0.95) / 0.23, 0, 1);
    };

    const thumbValue = (() => {
      const thumbTip = lm[4];
      const thumbMCP = lm[2];
      const indexMCP = lm[5];
      const spread = Utils.distance3D(thumbTip, indexMCP) / Math.max(1e-4, Utils.distance3D(thumbMCP, indexMCP));
      return Utils.clamp((spread - 1.0) / 0.55, 0, 1);
    })();

    return {
      thumb: thumbValue,
      index: extValue(8, 6),
      middle: extValue(12, 10),
      ring: extValue(16, 14),
      pinky: extValue(20, 18)
    };
  }

  /**
   * Body-style two-hand command extraction.
   * Right hand: FORWARD / UP / DOWN movement.
   * Left hand: PICK / PLACE command.
   */
  _computeBodyControl(rightLm, leftLm) {
    const rW = rightLm[0];
    const lW = leftLm[0];

    this.bodyState.rightY = Utils.ema(this.bodyState.rightY, rW.y, 0.35);
    this.bodyState.rightZ = Utils.ema(this.bodyState.rightZ, rW.z, 0.30);
    this.bodyState.leftY = Utils.ema(this.bodyState.leftY, lW.y, 0.35);

    if (this.bodyState.rightZBaseline == null) {
      this.bodyState.rightZBaseline = this.bodyState.rightZ;
    }
    const zDeltaRaw = this.bodyState.rightZ - this.bodyState.rightZBaseline;
    const prevRight = this.bodyState.rightAction;

    // Hysteresis for FORWARD so it doesn't flicker frame-to-frame.
    const forwardEnter = zDeltaRaw < -0.050 || this.bodyState.rightZ < -0.11;
    const forwardExit = zDeltaRaw > -0.026 && this.bodyState.rightZ > -0.08;

    // Update neutral baseline only when hand is not actively pushed forward.
    if (!(prevRight === 'FORWARD' && !forwardExit) && !forwardEnter) {
      this.bodyState.rightZBaseline = Utils.ema(this.bodyState.rightZBaseline, this.bodyState.rightZ, 0.05);
    }

    const zDelta = this.bodyState.rightZ - this.bodyState.rightZBaseline;

    let rightActionRaw = 'HOLD';
    if (prevRight === 'FORWARD') {
      rightActionRaw = forwardExit ? 'HOLD' : 'FORWARD';
    } else if (forwardEnter) {
      rightActionRaw = 'FORWARD';
    } else {
      // Y-axis deadband with hysteresis for UP / DOWN.
      const upEnter = 0.39, upExit = 0.45;
      const downEnter = 0.67, downExit = 0.61;

      if (prevRight === 'UP') {
        rightActionRaw = this.bodyState.rightY < upExit ? 'UP' : 'HOLD';
      } else if (prevRight === 'DOWN') {
        rightActionRaw = this.bodyState.rightY > downExit ? 'DOWN' : 'HOLD';
      } else if (this.bodyState.rightY < upEnter) {
        rightActionRaw = 'UP';
      } else if (this.bodyState.rightY > downEnter) {
        rightActionRaw = 'DOWN';
      }
    }

    let leftActionRaw = 'NONE';
    const prevLeft = this.bodyState.leftAction;
    const pickEnter = 0.40, pickExit = 0.47;
    const placeEnter = 0.68, placeExit = 0.60;

    if (prevLeft === 'PICK') {
      leftActionRaw = this.bodyState.leftY < pickExit ? 'PICK' : 'NONE';
    } else if (prevLeft === 'PLACE') {
      leftActionRaw = this.bodyState.leftY > placeExit ? 'PLACE' : 'NONE';
    } else if (this.bodyState.leftY < pickEnter) {
      leftActionRaw = 'PICK';
    } else if (this.bodyState.leftY > placeEnter) {
      leftActionRaw = 'PLACE';
    }

    // Majority smoothing to reduce classification jitter.
    const rightAction = this.bodyActionSmoother.right.push(rightActionRaw);
    const leftAction = this.bodyActionSmoother.left.push(leftActionRaw);
    this.bodyState.rightAction = rightAction;
    this.bodyState.leftAction = leftAction;

    return {
      active: true,
      rightAction,
      leftAction,
      rightX: 1 - rW.x,
      rightY: this.bodyState.rightY,
      rightZ: this.bodyState.rightZ,
      leftY: this.bodyState.leftY,
      zDelta
    };
  }

  // ─── Finger State Analysis ────────────────────────────────────────────────

  /**
   * Determine which fingers are EXTENDED vs CURLED.
   *
   * Logic for fingers 2–5 (index → pinky):
   *   A finger is extended when its TIP is significantly farther from the WRIST
   *   than its PIP (proximal interphalangeal) joint.
   *   This is rotation-invariant (works for any hand orientation).
   *
   * Logic for thumb:
   *   Compare the X distance from thumb-tip to index-MCP vs thumb-MCP to index-MCP.
   *   Extended when thumb is splayed outward.
   *
   * Returns: { thumb, index, middle, ring, pinky } → boolean
   */
  _getFingerStates(lm, handedness = 'Right') {
    const WRIST = lm[0];

    // Helper: distance from wrist to a landmark
    const dFromWrist = (pt) => Utils.distance3D(WRIST, pt);

    const vec = (from, to) => ({ x: to.x - from.x, y: to.y - from.y, z: (to.z || 0) - (from.z || 0) });
    const jointAngle = (a, b, c) => Utils.angleBetween(vec(b, a), vec(b, c));

    // Helper: is a finger extended? (reached + straight enough)
    const isExtended = (tipIdx, pipIdx, mcpIdx) => {
      const tipDist = dFromWrist(lm[tipIdx]);
      const pipDist = dFromWrist(lm[pipIdx]);
      const straightness = jointAngle(lm[mcpIdx], lm[pipIdx], lm[tipIdx]);

      // Tip should clearly extend beyond PIP and finger should be fairly straight.
      return tipDist > pipDist * 1.08 && straightness > 2.15;
    };

    // Thumb: combine straightness + reach + spread to avoid false negatives.
    const thumbExtended = (() => {
      const thumbTip = lm[4];
      const thumbIP = lm[3];
      const thumbMCP = lm[2];
      const indexMCP = lm[5];

      const thumbStraight = jointAngle(thumbMCP, thumbIP, thumbTip) > 2.0;
      const thumbReach = dFromWrist(thumbTip) > dFromWrist(thumbMCP) * 1.10;

      // Distance from thumb tip to index MCP baseline.
      const spreadDist = Utils.distance3D(thumbTip, indexMCP);
      const baseDist   = Utils.distance3D(thumbMCP, indexMCP);
      const thumbSpread = spreadDist > baseDist * 1.12;

      // Alternate signal for vertical thumbs-up where lateral spread is low.
      const thumbVertical = thumbTip.y < thumbIP.y - 0.012;

      // Keep handedness in the signature for future orientation refinements.
      void handedness;

      return (thumbStraight && thumbReach && thumbSpread) || (thumbVertical && thumbReach);
    })();

    return {
      thumb:  thumbExtended,
      index:  isExtended(8,  6,  5),
      middle: isExtended(12, 10, 9),
      ring:   isExtended(16, 14, 13),
      pinky:  isExtended(20, 18, 17)
    };
  }

  /**
   * Classify a gesture from the binary finger states.
   *
   * Pattern table:
   *  Gesture         | T  I  M  Ri Pi
   *  ────────────────|────────────────
   *  OPEN_PALM       | 1  1  1  1  1
   *  CLOSED_FIST     | 0  0  0  0  0
   *  TWO_FINGERS     | 0  1  1  0  0
   *  THREE_FINGERS   | 0  1  1  1  0
  *  FOUR_FINGERS    | 0  1  1  1  1
   *  THUMB_UP        | 1  0  0  0  0
   *  POINTING        | 0  1  0  0  0
   *
   * Confidence is calculated as the ratio of matched fingers to total fingers.
   */
  _classifyGesture(fs, lm, handedness = 'Right') {
    const { thumb: T, index: I, middle: M, ring: R, pinky: P } = fs;

    // Count extended fingers (for loose matching)
    const extCount = [T, I, M, R, P].filter(Boolean).length;

    const thumbIsUp = lm[4].y < lm[3].y - 0.012;

    // Keep handedness in signature for potential mirror-specific tuning later.
    void handedness;

    if (T && !I && !M && !R && !P && thumbIsUp) {
      return { gesture: 'THUMB_UP', confidence: 0.93 };
    }

    // Thumb can be noisy for these gestures; prioritize non-thumb fingers.
    if (I && M && !R && !P) {
      return { gesture: 'TWO_FINGERS', confidence: T ? 0.82 : 0.92 };
    }

    if (I && M && R && !P) {
      return { gesture: 'THREE_FINGERS', confidence: T ? 0.80 : 0.90 };
    }

    if (!T && I && M && R && P) {
      return { gesture: 'FOUR_FINGERS', confidence: 0.94 };
    }

    if (I && !M && !R && !P) {
      return { gesture: 'POINTING', confidence: T ? 0.78 : 0.88 };
    }

    if (T && I && M && R && P) {
      return { gesture: 'OPEN_PALM', confidence: 0.96 };
    }

    if (!I && !M && !R && !P && !T) {
      return { gesture: 'CLOSED_FIST', confidence: 0.95 };
    }

    // Fuzzy fallback based on count
    if (extCount >= 4) return { gesture: 'OPEN_PALM',    confidence: 0.6 };
    if (extCount <= 1) return { gesture: 'CLOSED_FIST',  confidence: 0.55 };

    return { gesture: 'NONE', confidence: 0.3 };
  }

  // ─── State Update ─────────────────────────────────────────────────────────

  _updateGesture(gesture, landmarks, confidence, secondaryControl = null, primaryGesture = gesture, bodyControl = null) {
    const changed = gesture !== this.currentGesture;
    this.currentGesture = gesture;
    this.confidence = confidence;
    this.onGestureChange({
      gesture,
      primaryGesture,
      confidence,
      changed,
      handX: this.handX,
      handY: this.handY,
      handZ: this.handZ,
      secondaryControl,
      bodyControl,
      landmarks
    });
  }

  // ─── Canvas Drawing ───────────────────────────────────────────────────────

  /**
   * Draw the hand skeleton: connections between landmarks + landmark dots.
   * Uses MediaPipe's canonical connection topology.
   */
  _drawLandmarks(lm, fingerStates) {
    const { ctx, canvas } = this;
    const W = canvas.width, H = canvas.height;

    // Convert normalized landmark to canvas pixels (mirrored X)
    const px = (pt) => ({ x: (1 - pt.x) * W, y: pt.y * H });

    // ── Draw connections ────────────────────────────────────────────────────
    const connections = [
      // Palm
      [0,1],[1,2],[2,3],[3,4],         // Thumb
      [0,5],[5,6],[6,7],[7,8],         // Index
      [5,9],[9,10],[10,11],[11,12],    // Middle
      [9,13],[13,14],[14,15],[15,16],  // Ring
      [13,17],[17,18],[18,19],[19,20], // Pinky
      [0,17],[5,9],[9,13],[0,5]        // Palm cross-connections
    ];

    // Color gradient from wrist (cool blue) to tip (hot cyan)
    connections.forEach(([a, b]) => {
      const pa = px(lm[a]), pb = px(lm[b]);
      const grad = ctx.createLinearGradient(pa.x, pa.y, pb.x, pb.y);
      grad.addColorStop(0, 'rgba(0,150,255,0.7)');
      grad.addColorStop(1, 'rgba(0,229,255,0.9)');
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.strokeStyle = grad;
      ctx.lineWidth = 2.5;
      ctx.lineCap = 'round';
      ctx.stroke();
    });

    // ── Draw landmark dots ──────────────────────────────────────────────────
    lm.forEach((pt, idx) => {
      const { x, y } = px(pt);
      const isJoint = [4,8,12,16,20].includes(idx); // Fingertips

      // Outer glow ring
      ctx.beginPath();
      ctx.arc(x, y, isJoint ? 9 : 5, 0, Math.PI * 2);
      ctx.fillStyle = isJoint ? 'rgba(0,229,255,0.2)' : 'rgba(0,150,255,0.15)';
      ctx.fill();

      // Core dot
      ctx.beginPath();
      ctx.arc(x, y, isJoint ? 5 : 3, 0, Math.PI * 2);
      ctx.fillStyle = isJoint ? '#00e5ff' : '#80c8ff';
      ctx.fill();

      // Highlight ring
      ctx.beginPath();
      ctx.arc(x, y, isJoint ? 5 : 3, 0, Math.PI * 2);
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.stroke();
    });

    // ── Finger state indicators (mini icons at fingertips) ─────────────────
    const fingerTips = [
      { idx: 4,  name: 'T', extended: fingerStates.thumb  },
      { idx: 8,  name: 'I', extended: fingerStates.index  },
      { idx: 12, name: 'M', extended: fingerStates.middle },
      { idx: 16, name: 'R', extended: fingerStates.ring   },
      { idx: 20, name: 'P', extended: fingerStates.pinky  },
    ];

    fingerTips.forEach(({ idx, name, extended }) => {
      const { x, y } = px(lm[idx]);
      ctx.font = 'bold 10px "Share Tech Mono"';
      ctx.textAlign = 'center';
      ctx.fillStyle = extended ? '#39ff14' : '#ff4455';
      ctx.fillText(name, x, y - 12);
    });
  }

  /** Draw a corner HUD badge with gesture name & confidence bar */
  _drawGestureHUD(gesture, fingerStates) {
    const { ctx, canvas } = this;
    const meta = this.GESTURE_META[gesture] || this.GESTURE_META['NONE'];

    // ── Corner badge ────────────────────────────────────────────────────────
    const bx = 12, by = 12, bw = 220, bh = 68;
    ctx.fillStyle = 'rgba(5,8,16,0.82)';
    ctx.beginPath();
    ctx.roundRect(bx, by, bw, bh, 6);
    ctx.fill();
    ctx.strokeStyle = meta.color;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    // Icon
    ctx.font = '26px sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(meta.icon, bx + 12, by + 40);

    // Label
    ctx.font = 'bold 14px "Rajdhani", sans-serif';
    ctx.fillStyle = meta.color;
    ctx.fillText(meta.label, bx + 46, by + 26);

    // Description
    ctx.font = '11px "Share Tech Mono", monospace';
    ctx.fillStyle = '#8899bb';
    ctx.fillText(meta.desc, bx + 46, by + 42);

    // Confidence bar
    const barX = bx + 10, barY = by + 56, barW = bw - 20, barH = 5;
    ctx.fillStyle = 'rgba(255,255,255,0.1)';
    ctx.fillRect(barX, barY, barW, barH);
    ctx.fillStyle = meta.color;
    ctx.fillRect(barX, barY, barW * this.confidence, barH);

    // Finger state icons (bottom strip)
    const states = [
      { label: 'T', val: fingerStates?.thumb  },
      { label: 'I', val: fingerStates?.index  },
      { label: 'M', val: fingerStates?.middle },
      { label: 'R', val: fingerStates?.ring   },
      { label: 'P', val: fingerStates?.pinky  },
    ];
    const sw = canvas.width, sy = canvas.height - 22;
    ctx.fillStyle = 'rgba(5,8,16,0.75)';
    ctx.fillRect(0, sy - 6, sw, 28);

    states.forEach((s, i) => {
      const sx = 30 + i * 50;
      ctx.font = '10px "Share Tech Mono"';
      ctx.textAlign = 'center';
      ctx.fillStyle = '#4a5a7a';
      ctx.fillText(s.label, sx, sy + 4);
      ctx.beginPath();
      ctx.arc(sx, sy + 14, 5, 0, Math.PI * 2);
      ctx.fillStyle = s.val ? '#39ff14' : '#ff4455';
      ctx.fill();
    });
  }

  /** Render a subtle "waiting" overlay when no hand is detected */
  _drawNoHandOverlay() {
    const { ctx, canvas } = this;
    const cx = canvas.width / 2, cy = canvas.height / 2;
    const t = Date.now() / 1000;

    // Pulsing circle
    const pulse = 0.5 + 0.5 * Math.sin(t * 2);
    ctx.beginPath();
    ctx.arc(cx, cy, 60 + 15 * pulse, 0, Math.PI * 2);
    ctx.strokeStyle = `rgba(0,229,255,${0.15 + 0.1 * pulse})`;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(cx, cy, 40 + 5 * pulse, 0, Math.PI * 2);
    ctx.strokeStyle = `rgba(0,229,255,${0.1 + 0.1 * pulse})`;
    ctx.lineWidth = 1;
    ctx.stroke();

    // Crosshair
    const ch = 20;
    ctx.strokeStyle = `rgba(0,229,255,${0.3 + 0.2 * pulse})`;
    ctx.lineWidth = 1;
    [[-ch,-ch,ch,-ch],[ch,-ch,ch,ch],[ch,ch,-ch,ch],[-ch,ch,-ch,-ch]].forEach(([x1,y1,x2,y2]) => {
      ctx.beginPath();
      ctx.moveTo(cx + x1, cy + y1);
      ctx.lineTo(cx + x2, cy + y2);
      ctx.stroke();
    });

    ctx.font = '13px "Share Tech Mono", monospace';
    ctx.fillStyle = `rgba(0,229,255,${0.5 + 0.3 * pulse})`;
    ctx.textAlign = 'center';
    ctx.fillText('SCANNING FOR HAND...', cx, cy + 90);
  }

  // ─── Accessors ─────────────────────────────────────────────────────────────

  getGesture()    { return this.currentGesture; }
  getHandX()      { return this.handX; }
  getHandY()      { return this.handY; }
  getLandmarks()  { return this.lastLandmarks; }
  getMeta(gesture) {
    return this.GESTURE_META[gesture] || this.GESTURE_META['NONE'];
  }
}
