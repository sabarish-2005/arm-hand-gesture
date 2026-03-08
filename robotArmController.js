/**
 * robotArmController.js — Gesture Command → Joint Rotation Controller
 *
 * Translates high-level gesture events from GestureDetector into target
 * joint angles, then drives those angles toward the target each frame
 * using lerp-based smooth interpolation.
 *
 * Control Mapping:
 * ─────────────────────────────────────────────────────────────────────────
 *  OPEN_PALM     │ Position control: hand X → base yaw, hand Y → shoulder
 *  CLOSED_FIST   │ Halt: freeze all joints in place (dead-man's switch)
 *  TWO_FINGERS   │ Grip: close fingers (pick/grasp mode)
 *  THREE_FINGERS │ Smart pick/release (pick when empty, release when attached)
 *  FOUR_FINGERS  │ Strong grab assist (extra pickup help)
 *  THUMB_UP      │ Wrist: rotate wrist ±90°, elbow preset extend
 *  POINTING      │ Fine aim: shoulder + wrist track hand Y with high gain
 *  NONE          │ Idle: arm returns to home pose gradually
 * ─────────────────────────────────────────────────────────────────────────
 *
 * Joint Angle Convention:
 *   All angles are stored in RADIANS internally.
 *   Positive rotations follow the right-hand rule for each pivot axis.
 *   Elbow: 0 = straight, positive = bent (inward flex)
 *   Base:  0 = forward, positive = counter-clockwise (from above)
 */

class RobotArmController {
  /**
   * @param {Object} pivots  – { base, shoulder, elbow, wristPitch, wristRoll, gripLeft, gripRight }
   * @param {Object} limits  – joint limit objects from RobotArmModel
   * @param {Object} armModel – RobotArmModel instance (for LED state updates)
   */
  constructor(pivots, limits, armModel) {
    this.pivots   = pivots;
    this.limits   = limits;
    this.armModel = armModel;

    // ── Current joint angles (actual rendered state) ─────────────────────
    this.current = {
      base:       0,
      shoulder:   -0.3,
      elbow:      0.7,
      wristPitch: 0,
      wristRoll:  0,
      gripper:    0.08    // Normalized 0 (closed) → 1 (open)
    };

    // ── Target joint angles (driven by gesture commands) ─────────────────
    this.target = { ...this.current };

    // ── Home (rest) pose ────────────────────────────────────────────────
    this.HOME_POSE = {
      base:       0,
      shoulder:   -0.3,
      elbow:      0.7,
      wristPitch: 0,
      wristRoll:  0,
      gripper:    0.08
    };

    // ── Preset poses ────────────────────────────────────────────────────
    this.POSES = {
      READY: {
        base:       0,
        shoulder:  -0.5,
        elbow:      0.9,
        wristPitch: 0,
        wristRoll:  0,
        gripper:    0.08
      },
      PICK: {
        base:       0,
        shoulder:  -0.6,
        elbow:      1.1,
        wristPitch: 0.3,
        wristRoll:  0,
        gripper:    0.0   // Closed
      },
      RELEASE: {
        base:       0,
        shoulder:  -0.45,
        elbow:      0.8,
        wristPitch: 0.2,
        wristRoll:  0,
        gripper:    1.0   // Open
      },
      WRIST_ROTATE: {
        base:       0,
        shoulder:  -0.3,
        elbow:      0.6,
        wristPitch: 0,
        wristRoll:  Math.PI / 2,
        gripper:    0.05
      }
    };

    // ── Interpolation speed (fraction per frame at 60fps) ────────────────
    this.SPEED = {
      base:       0.05,
      shoulder:   0.06,
      elbow:      0.07,
      wristPitch: 0.09,
      wristRoll:  0.07,
      gripper:    0.08
    };

    // ── Control state ──────────────────────────────────────────────────
    this.currentGesture = 'NONE';
    this.prevGesture    = 'NONE';
    this.isHalted       = false;
    this.wristToggle    = false;    // Thumb-up toggles wrist roll
    this.gripProgress   = 0;       // 0=open, 1=closed
    this.modeTimer      = 0;       // How long current gesture has been active

    // ── Hand position (normalized 0-1, smoothed by GestureDetector) ─────
    this.handX = 0.5;
    this.handY = 0.5;
    this.handZ = 0.0;

    // ── Status history ─────────────────────────────────────────────────
    this.commandLog = [];
    this.onStateChange = null;      // Callback: (state) => void

    // Manual fallback mode: keyboard can directly control joints.
    this.manualMode = false;

    // Approx arm link lengths for object-pick targeting IK.
    this.ARM_KIN = { upper: 2.0, forearm: 1.6 };
    this._tmpShoulderPos = (typeof THREE !== 'undefined') ? new THREE.Vector3() : null;
    this._tmpObjectPos = (typeof THREE !== 'undefined') ? new THREE.Vector3() : null;
    this.bodyPrevLeftAction = 'NONE';
  }

  // ─── Gesture Input Handler ────────────────────────────────────────────────

  /**
   * Receive a gesture result from GestureDetector and update target joint angles.
   * Called once per MediaPipe frame (decoupled from render loop).
   *
   * @param {Object} result – { gesture, handX, handY, handZ, confidence, changed }
   */
  handleGesture(result) {
    if (this.manualMode) return;

    const { gesture, handX, handY, handZ, confidence, secondaryControl, bodyControl } = result;

    this.handX = handX;
    this.handY = handY;
    this.handZ = handZ;
    this.prevGesture = this.currentGesture;

    if (bodyControl?.active) {
      if (this.currentGesture !== 'BODY_GESTURE') {
        this.modeTimer = 0;
        this._logCommand('BODY_GESTURE', confidence);
      }
      this.currentGesture = 'BODY_GESTURE';
      this.modeTimer++;
      this.isHalted = false;
      this._applyBodyGestureControl(bodyControl);
      this.armModel.setArmState(bodyControl.leftAction === 'PICK' ? 'gripping' : 'active');
      return;
    }

    // Two-hand mode: primary hand keeps tracking, secondary hand fingers drive joints.
    if (secondaryControl?.active) {
      if (this.currentGesture !== 'DUAL_HAND') {
        this.modeTimer = 0;
        this._logCommand('DUAL_HAND', confidence);
      }
      this.currentGesture = 'DUAL_HAND';
      this.modeTimer++;
      this.isHalted = false;
      this._applyDualHandFingerControl(secondaryControl);
      this.armModel.setArmState('active');
      return;
    }

    if (gesture !== this.currentGesture) {
      this.modeTimer = 0;
      this._logCommand(gesture, confidence);
    }

    this.currentGesture = gesture;
    this.modeTimer++;

    // ── Map gesture → target joint angles ──────────────────────────────
    switch (gesture) {

      // ──────────────────────────────────────────────────────────────────
      // OPEN PALM: Full position control
      //   hand.X (normalized, mirrored) → base yaw: maps [0,1] → [-π/2, π/2]
      //   hand.Y (normalized, inverted) → shoulder: maps [0,1] → [-π/2, π/6]
      //   Elbow auto-adjusts to keep end-effector at a reasonable height.
      // ──────────────────────────────────────────────────────────────────
      case 'OPEN_PALM': {
        this.isHalted = false;
        const depthT = Utils.mapRange(handZ, -0.22, 0.18, 1, 0);

        // Base rotation: center of frame = 0°, right = positive, left = negative
        this.target.base = Utils.mapRange(handX, 0.05, 0.95,
          this.limits.base.min * 0.7,
          this.limits.base.max * 0.7
        );

        // Shoulder elevation: raise hand → shoulder lifts (lower Y in image = higher in 3D)
        this.target.shoulder = Utils.mapRange(1 - handY, 0.08, 0.92,
          this.limits.shoulder.min * 0.98, // Give full downward reach
          this.limits.shoulder.max * 0.72  // Limit over-lift for better picking
        );

        // Elbow auto-follows shoulder for a smooth arc
        // As shoulder goes more negative (forward), elbow bends more
        const shoulderT = Utils.mapRange(this.target.shoulder,
          this.limits.shoulder.min, this.limits.shoulder.max, 0, 1);
        const elbowFromShoulder = Utils.lerp(
          this.limits.elbow.max * 0.92,
          this.limits.elbow.max * 0.18,
          shoulderT
        );
        const elbowFromDepth = Utils.mapRange(depthT, 0, 1,
          this.limits.elbow.max * 0.96,
          this.limits.elbow.max * 0.24
        );
        this.target.elbow = Utils.lerp(elbowFromShoulder, elbowFromDepth, 0.45);

        // Wrist pitch: auto-level (keep end effector roughly horizontal)
        // Compensate for shoulder + elbow angles
        this.target.wristPitch = Utils.clamp(
          -(this.target.shoulder + this.target.elbow * 0.58) * 0.62 - 0.08 + (depthT - 0.5) * 0.20,
          this.limits.wristPitch.min,
          this.limits.wristPitch.max
        );

        this.target.gripper = this.HOME_POSE.gripper;
        this.armModel.setArmState('active');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // CLOSED FIST: Dead-man's switch — freeze ALL joints
      // ──────────────────────────────────────────────────────────────────
      case 'CLOSED_FIST': {
        this.isHalted = true;
        // Target = current (arm stays exactly where it is)
        Object.keys(this.current).forEach(k => this.target[k] = this.current[k]);
        this.armModel.setArmState('idle');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // TWO FINGERS: Grip / Pick
      //   Slowly closes the gripper fingers.
      //   Also sets arm to a pick-ready pose if transitioning from another state.
      // ──────────────────────────────────────────────────────────────────
      case 'TWO_FINGERS': {
        this.isHalted = false;

        // First try to bend/aim toward the object for real pickup.
        const aimedToObject = this._aimTowardPickObject();

        // Gradually increase grip pressure over time
        this.gripProgress = Math.min(this.gripProgress + 0.018, 1.0);
        this.target.gripper = Utils.lerp(0.08, 0.0, this.gripProgress);

        // Periodic non-snap attach attempts improve real pickup reliability.
        if (this.modeTimer % 6 === 0 && this.armModel?.forceAttachObject) {
          this.armModel.forceAttachObject(false);
        }

        // Fallback to static pick pose only when object targeting is unavailable.
        if (!aimedToObject) {
          this.target.shoulder   = Utils.lerp(this.target.shoulder,   this.POSES.PICK.shoulder,   0.03);
          this.target.elbow      = Utils.lerp(this.target.elbow,      this.POSES.PICK.elbow,      0.03);
          this.target.wristPitch = Utils.lerp(this.target.wristPitch, this.POSES.PICK.wristPitch, 0.03);
        }

        this.armModel.setArmState('gripping');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // THREE FINGERS: Release / Open gripper
      // ──────────────────────────────────────────────────────────────────
      case 'THREE_FINGERS': {
        this.isHalted = false;

        // Smart behavior: if empty, use 3-fingers as an alternate pick command.
        const attached = !!(this.armModel?.isObjectAttached && this.armModel.isObjectAttached());
        if (!attached) {
          const aimedToObject = this._aimTowardPickObject();
          this.gripProgress = Math.min(this.gripProgress + 0.020, 1.0);
          this.target.gripper = Utils.lerp(0.08, 0.0, this.gripProgress);

          if (!aimedToObject) {
            this.target.shoulder = Utils.lerp(this.target.shoulder, this.POSES.PICK.shoulder, 0.04);
            this.target.elbow = Utils.lerp(this.target.elbow, this.POSES.PICK.elbow, 0.04);
            this.target.wristPitch = Utils.lerp(this.target.wristPitch, this.POSES.PICK.wristPitch, 0.04);
          }

          if (this.modeTimer % 5 === 0 && this.armModel?.forceAttachObject) {
            const ok = this.armModel.forceAttachObject(false);
            if (!ok && this.alignForGrab) this.alignForGrab();
          }
          this.armModel.setArmState('gripping');
          break;
        }

        // Quickly open the gripper
        this.gripProgress = Math.max(this.gripProgress - 0.025, 0.0);
        this.target.gripper = Utils.lerp(0.08, 0.0, this.gripProgress);

        // Also open fully
        this.target.gripper = Math.min(this.target.gripper + 0.015, 1.0);
        this.target.gripper = Utils.clamp(this.target.gripper, 0, 1);

        // Blend toward release pose
        this.target.shoulder   = Utils.lerp(this.target.shoulder,   this.POSES.RELEASE.shoulder,   0.04);
        this.target.elbow      = Utils.lerp(this.target.elbow,      this.POSES.RELEASE.elbow,      0.04);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, this.POSES.RELEASE.wristPitch, 0.04);

        this.armModel.setArmState('active');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // FOUR FINGERS: Strong assisted pickup command
      // ──────────────────────────────────────────────────────────────────
      case 'FOUR_FINGERS': {
        this.isHalted = false;

        const aimedToObject = this._aimTowardPickObject();
        this.gripProgress = Math.min(this.gripProgress + 0.024, 1.0);
        this.target.gripper = Utils.lerp(0.08, 0.0, this.gripProgress);

        if (!aimedToObject) {
          this.target.shoulder = Utils.lerp(this.target.shoulder, this.POSES.PICK.shoulder, 0.05);
          this.target.elbow = Utils.lerp(this.target.elbow, this.POSES.PICK.elbow, 0.05);
          this.target.wristPitch = Utils.lerp(this.target.wristPitch, this.POSES.PICK.wristPitch, 0.05);
        }

        if (this.modeTimer % 4 === 0 && this.armModel?.forceAttachObject) {
          const ok = this.armModel.forceAttachObject(false);
          if (!ok && this.alignForGrab) this.alignForGrab();
        }

        this.armModel.setArmState('gripping');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // THUMB UP: Toggle wrist roll ±90°
      //   On first frame of this gesture: toggle between 0 and π/2
      //   Arm moves to WRIST_ROTATE pose
      // ──────────────────────────────────────────────────────────────────
      case 'THUMB_UP': {
        this.isHalted = false;

        // Toggle wrist roll on fresh gesture entry
        if (this.prevGesture !== 'THUMB_UP') {
          this.wristToggle = !this.wristToggle;
        }

        this.target.wristRoll  = this.wristToggle ? Math.PI / 2 : -Math.PI / 2;
        this.target.shoulder   = Utils.lerp(this.target.shoulder,   this.POSES.WRIST_ROTATE.shoulder,   0.04);
        this.target.elbow      = Utils.lerp(this.target.elbow,      this.POSES.WRIST_ROTATE.elbow,      0.04);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, this.POSES.WRIST_ROTATE.wristPitch, 0.05);

        // Also allow base rotation via hand X
        this.target.base = Utils.mapRange(handX, 0.05, 0.95,
          this.limits.base.min * 0.5,
          this.limits.base.max * 0.5
        );

        this.armModel.setArmState('active');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // POINTING: Fine-aim mode
      //   High-gain tracking of hand Y → shoulder + wrist pitch
      //   Hand X → base yaw (same as OPEN_PALM but higher gain)
      // ──────────────────────────────────────────────────────────────────
      case 'POINTING': {
        this.isHalted = false;
        const depthT = Utils.mapRange(handZ, -0.22, 0.18, 1, 0);

        this.target.base = Utils.mapRange(handX, 0.05, 0.95,
          this.limits.base.min * 0.8,
          this.limits.base.max * 0.8
        );
        this.target.shoulder = Utils.mapRange(1 - handY, 0.15, 0.85,
          this.limits.shoulder.min * 0.9,
          this.limits.shoulder.max * 0.9
        );
        this.target.elbow      = Utils.lerp(this.target.elbow, Utils.lerp(1.15, 0.35, depthT), 0.08);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, 0.0, 0.05);

        this.armModel.setArmState('active');
        break;
      }

      // ──────────────────────────────────────────────────────────────────
      // NO HAND: Slowly return to home pose
      // ──────────────────────────────────────────────────────────────────
      case 'NONE':
      default: {
        this.isHalted = false;
        const blend = 0.015; // Slow drift home
        Object.keys(this.HOME_POSE).forEach(k => {
          this.target[k] = Utils.lerp(this.target[k], this.HOME_POSE[k], blend);
        });
        this.gripProgress = Utils.lerp(this.gripProgress, 0, 0.05);
        this.armModel.setArmState('idle');
        break;
      }
    }
  }

  // ─── Render Update (called every animation frame) ─────────────────────────

  /**
   * Interpolate current joint angles toward targets and apply to Three.js pivots.
   * Call this once per requestAnimationFrame.
   *
   * Joint angle application:
   *   base       → rotation.y  (yaw around vertical axis)
   *   shoulder   → rotation.z  (pitch, world Z = horizontal)
   *   elbow      → rotation.z  (pitch)
   *   wristPitch → rotation.z  (pitch)
   *   wristRoll  → rotation.x  (roll around arm's local X)
   *   gripper    → position.x  (translate fingers ±)
   */
  update() {
    if (this.isHalted) return;

    const { current, target, limits, SPEED, pivots } = this;

    // ── Interpolate each joint angle toward its target ──────────────────
    // Using lerp ensures smooth, damped motion — never jumpy.
    current.base       = Utils.lerp(current.base,       target.base,       SPEED.base);
    current.shoulder   = Utils.lerp(current.shoulder,   target.shoulder,   SPEED.shoulder);
    current.elbow      = Utils.lerp(current.elbow,      target.elbow,      SPEED.elbow);
    current.wristPitch = Utils.lerp(current.wristPitch, target.wristPitch, SPEED.wristPitch);
    current.wristRoll  = Utils.lerp(current.wristRoll,  target.wristRoll,  SPEED.wristRoll);
    current.gripper    = Utils.lerp(current.gripper,    target.gripper,    SPEED.gripper);

    // ── Enforce joint limits ─────────────────────────────────────────────
    current.base       = Utils.clamp(current.base,       limits.base.min,       limits.base.max);
    current.shoulder   = Utils.clamp(current.shoulder,   limits.shoulder.min,   limits.shoulder.max);
    current.elbow      = Utils.clamp(current.elbow,      limits.elbow.min,      limits.elbow.max);
    current.wristPitch = Utils.clamp(current.wristPitch, limits.wristPitch.min, limits.wristPitch.max);
    current.wristRoll  = Utils.clamp(current.wristRoll,  limits.wristRoll.min,  limits.wristRoll.max);
    current.gripper    = Utils.clamp(current.gripper,    0,                     1);

    // ── Apply to Three.js pivot groups ──────────────────────────────────
    if (pivots.base)       pivots.base.rotation.y       = current.base;
    if (pivots.shoulder)   pivots.shoulder.rotation.z   = current.shoulder;
    // Rig elbow axis is authored opposite to controller convention.
    // Invert sign so positive elbow bend drives the forearm downward.
    if (pivots.elbow)      pivots.elbow.rotation.z      = -current.elbow;
    if (pivots.wristPitch) pivots.wristPitch.rotation.z = current.wristPitch;
    if (pivots.wristRoll)  pivots.wristRoll.rotation.x  = current.wristRoll;

    // ── Gripper: symmetric finger separation ────────────────────────────
    // gripper value 0 = closed (fingers at x=±0.07)
    // gripper value 1 = open   (fingers at x=±0.18)
    const gripOffset = Utils.lerp(0.07, 0.20, current.gripper);
    if (pivots.gripLeft)  pivots.gripLeft.position.x  = -gripOffset;
    if (pivots.gripRight) pivots.gripRight.position.x = +gripOffset;

    // ── Cosmetic piston animation ─────────────────────────────────────
    if (this.armModel) this.armModel.updatePistons(current.elbow);

    // ── Pick-and-place simulation (object follows gripper when grabbed) ─
    if (this.armModel?.updatePickAndPlace) {
      this.armModel.updatePickAndPlace(current.gripper, this.currentGesture);
    }
  }

  /** Enable/disable manual keyboard control mode. */
  setManualMode(enabled) {
    this.manualMode = !!enabled;
    if (this.manualMode) {
      this.isHalted = false;
      this.currentGesture = 'MANUAL';
      if (this.armModel) this.armModel.setArmState('active');
    }
  }

  /** Small joint-step motion for keyboard fallback control. */
  nudgeJoint(joint, delta) {
    if (!(joint in this.target)) return;
    const lim = this.limits[joint] || { min: -Math.PI, max: Math.PI };
    this.target[joint] = Utils.clamp(this.target[joint] + delta, lim.min, lim.max);
    this.isHalted = false;
    this.currentGesture = this.manualMode ? 'MANUAL' : this.currentGesture;
  }

  /** Manual gripper open/close. */
  nudgeGripper(delta) {
    this.target.gripper = Utils.clamp(this.target.gripper + delta, 0, 1);
    this.isHalted = false;
    if (this.armModel) {
      this.armModel.setArmState(this.target.gripper < 0.2 ? 'gripping' : 'active');
    }
  }

  forceGrab(snap = false) {
    this.target.gripper = 0;
    return this.armModel?.forceAttachObject ? this.armModel.forceAttachObject(snap) : false;
  }

  forceRelease() {
    this.target.gripper = 0.9;
    return this.armModel?.forceReleaseObject ? this.armModel.forceReleaseObject() : false;
  }

  /** Move arm toward object pickup pose so next grab attempt can succeed. */
  alignForGrab() {
    const ok = this._aimTowardPickObject();
    if (ok) {
      this.target.gripper = 0.02;
      this.isHalted = false;
      this.currentGesture = this.manualMode ? 'MANUAL' : 'ASSIST_ALIGN';
    }
    return ok;
  }

  /**
   * Secondary-hand finger mapping (0..1):
   * thumb→base, index→shoulder, middle→elbow, ring→wristPitch, pinky→gripper.
   */
  _applyDualHandFingerControl(ctrl) {
    const thumb = Utils.clamp(ctrl.thumb ?? 0, 0, 1);
    const index = Utils.clamp(ctrl.index ?? 0, 0, 1);
    const middle = Utils.clamp(ctrl.middle ?? 0, 0, 1);
    const ring = Utils.clamp(ctrl.ring ?? 0, 0, 1);
    const pinky = Utils.clamp(ctrl.pinky ?? 0, 0, 1);

    this.target.base = Utils.mapRange(thumb, 0, 1,
      this.limits.base.min * 0.7,
      this.limits.base.max * 0.7
    );
    this.target.shoulder = Utils.mapRange(index, 0, 1,
      this.limits.shoulder.min,
      this.limits.shoulder.max * 0.85
    );
    this.target.elbow = Utils.mapRange(middle, 0, 1,
      this.limits.elbow.min,
      this.limits.elbow.max * 0.96
    );
    this.target.wristPitch = Utils.mapRange(ring, 0, 1,
      this.limits.wristPitch.min,
      this.limits.wristPitch.max
    );
    this.target.gripper = Utils.mapRange(pinky, 0, 1, 0, 1);

    // Keep wrist roll stable in finger mode unless a separate gesture sets it.
    this.target.wristRoll = Utils.lerp(this.target.wristRoll, 0, 0.08);
  }

  /**
   * Body command mapping:
   * Right hand FORWARD/UP/DOWN → arm motion.
   * Left hand UP/DOWN (PICK/PLACE) → gripper + pick-place action.
   */
  _applyBodyGestureControl(ctrl) {
    const rightAction = ctrl.rightAction || 'HOLD';
    const leftAction = ctrl.leftAction || 'NONE';

    if (typeof ctrl.rightX === 'number') {
      this.target.base = Utils.mapRange(ctrl.rightX, 0.08, 0.92,
        this.limits.base.min * 0.65,
        this.limits.base.max * 0.65
      );
    }

    switch (rightAction) {
      case 'FORWARD': {
        this.target.shoulder = Utils.lerp(this.target.shoulder, this.limits.shoulder.min * 0.90, 0.12);
        this.target.elbow = Utils.lerp(this.target.elbow, this.limits.elbow.max * 0.76, 0.12);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, 0.35, 0.12);
        break;
      }
      case 'UP': {
        this.target.shoulder = Utils.lerp(this.target.shoulder, this.limits.shoulder.max * 0.70, 0.12);
        this.target.elbow = Utils.lerp(this.target.elbow, this.limits.elbow.max * 0.22, 0.10);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, -0.18, 0.10);
        break;
      }
      case 'DOWN': {
        this.target.shoulder = Utils.lerp(this.target.shoulder, this.limits.shoulder.min * 0.95, 0.12);
        this.target.elbow = Utils.lerp(this.target.elbow, this.limits.elbow.max * 0.86, 0.12);
        this.target.wristPitch = Utils.lerp(this.target.wristPitch, 0.46, 0.12);
        break;
      }
      case 'HOLD':
      default:
        // Gentle continuous hold posture from right-hand height.
        if (typeof ctrl.rightY === 'number') {
          const holdShoulder = Utils.mapRange(ctrl.rightY, 0.18, 0.82,
            this.limits.shoulder.max * 0.55,
            this.limits.shoulder.min * 0.70
          );
          this.target.shoulder = Utils.lerp(this.target.shoulder, holdShoulder, 0.06);
          this.target.elbow = Utils.lerp(this.target.elbow, this.limits.elbow.max * 0.58, 0.05);
          this.target.wristPitch = Utils.lerp(this.target.wristPitch, 0.18, 0.06);
        }
        break;
    }

    if (leftAction === 'PICK') {
      this._aimTowardPickObject();
      this.target.gripper = Utils.clamp(this.target.gripper - 0.05, 0, 1);
      this.gripProgress = Utils.clamp(this.gripProgress + 0.03, 0, 1);

      // Edge-triggered pick command: try once when hand goes up.
      if (this.bodyPrevLeftAction !== 'PICK') {
        const ok = this.forceGrab(false);
        if (!ok) this.alignForGrab();
      }
    } else if (leftAction === 'PLACE') {
      this.target.gripper = Utils.clamp(this.target.gripper + 0.08, 0, 1);
      this.gripProgress = Utils.clamp(this.gripProgress - 0.04, 0, 1);
      if (this.bodyPrevLeftAction !== 'PLACE' && this.armModel?.isObjectAttached?.()) {
        this.armModel.forceReleaseObject();
      }
    }

    this.bodyPrevLeftAction = leftAction;
  }

  /**
   * Aim arm joints toward the movable object using a lightweight 2-link IK.
   * Returns true when targeting data is available and applied.
   */
  _aimTowardPickObject() {
    if (!this.armModel?.getPickObject || !this.pivots.shoulder) return false;
    if (!this._tmpShoulderPos || !this._tmpObjectPos) return false;

    const pickObj = this.armModel.getPickObject();
    if (!pickObj) return false;
    if (this.armModel.isObjectAttached && this.armModel.isObjectAttached()) return false;

    this.pivots.shoulder.getWorldPosition(this._tmpShoulderPos);
    pickObj.getWorldPosition(this._tmpObjectPos);

    const targetX = this._tmpObjectPos.x;
    const targetY = this._tmpObjectPos.y + 0.10;
    const targetZ = this._tmpObjectPos.z;

    const dx = targetX - this._tmpShoulderPos.x;
    const dz = targetZ - this._tmpShoulderPos.z;
    const horizontal = Math.max(0.001, Math.hypot(dx, dz));
    const vertical = targetY - this._tmpShoulderPos.y;

    const L1 = this.ARM_KIN.upper;
    const L2 = this.ARM_KIN.forearm;
    const minReach = Math.abs(L1 - L2) + 0.04;
    const maxReach = (L1 + L2) - 0.08;
    const reach = Utils.clamp(Math.hypot(horizontal, vertical), minReach, maxReach);

    const baseYaw = Math.atan2(dx, dz);
    const aim = Math.atan2(vertical, horizontal);

    const cosShoulder = Utils.clamp((L1 * L1 + reach * reach - L2 * L2) / (2 * L1 * reach), -1, 1);
    const shoulderOffset = Math.acos(cosShoulder);
    const shoulder = aim - shoulderOffset;

    const cosElbowInternal = Utils.clamp((L1 * L1 + L2 * L2 - reach * reach) / (2 * L1 * L2), -1, 1);
    const elbow = Math.PI - Math.acos(cosElbowInternal);

    this.target.base = Utils.clamp(baseYaw, this.limits.base.min, this.limits.base.max);
    this.target.shoulder = Utils.clamp(shoulder, this.limits.shoulder.min, this.limits.shoulder.max);
    this.target.elbow = Utils.clamp(elbow, this.limits.elbow.min, this.limits.elbow.max);
    this.target.wristPitch = Utils.clamp(
      -(this.target.shoulder + this.target.elbow * 0.82) - 0.08,
      this.limits.wristPitch.min,
      this.limits.wristPitch.max
    );
    this.target.wristRoll = Utils.lerp(this.target.wristRoll, 0, 0.2);

    return true;
  }

  // ─── Status / Telemetry ───────────────────────────────────────────────────

  /** Get current joint angles formatted for UI display */
  getTelemetry() {
    const c = this.current;
    return {
      base:       { deg: Utils.radToDeg(c.base).toFixed(1),       rad: c.base.toFixed(3) },
      shoulder:   { deg: Utils.radToDeg(c.shoulder).toFixed(1),   rad: c.shoulder.toFixed(3) },
      elbow:      { deg: Utils.radToDeg(c.elbow).toFixed(1),      rad: c.elbow.toFixed(3) },
      wristPitch: { deg: Utils.radToDeg(c.wristPitch).toFixed(1), rad: c.wristPitch.toFixed(3) },
      wristRoll:  { deg: Utils.radToDeg(c.wristRoll).toFixed(1),  rad: c.wristRoll.toFixed(3) },
      gripper:    { pct: (c.gripper * 100).toFixed(0),            raw: c.gripper.toFixed(3) },
      gesture:    this.currentGesture,
      halted:     this.isHalted
    };
  }

  /** Get normalized angle for a gauge (0–1 within joint limits) */
  getNormalizedAngle(joint) {
    const lim = this.limits[joint] || { min: -Math.PI, max: Math.PI };
    const cur = this.current[joint] || 0;
    return Utils.mapRange(cur, lim.min, lim.max, 0, 1);
  }

  /** Log a command with timestamp */
  _logCommand(gesture, confidence) {
    const entry = {
      time: new Date().toLocaleTimeString(),
      gesture,
      confidence: (confidence * 100).toFixed(0) + '%'
    };
    this.commandLog.unshift(entry);
    if (this.commandLog.length > 8) this.commandLog.pop();
    if (this.onStateChange) this.onStateChange(entry);
  }

  getCommandLog() { return this.commandLog; }
}
