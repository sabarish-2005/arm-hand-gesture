/**
 * robotArmModel.js — 3D Robotic Arm Construction (Three.js)
 *
 * Builds a multi-joint industrial robotic arm with the following DOF hierarchy:
 *
 *   World
 *   └── armRoot (scene anchor)
 *       └── basePlatform (static floor mount)
 *           └── basePivot   [DOF 1: Yaw  — Y-axis ±180°]
 *               └── lowerBody
 *                   └── shoulderPivot [DOF 2: Pitch — Z-axis -90°→60°]
 *                       └── upperArm
 *                           └── elbowPivot [DOF 3: Pitch — Z-axis 0°→150°]
 *                               └── forearm
 *                                   └── wristPivot [DOF 4: Pitch — Z-axis ±90°]
 *                                       └── wristRollPivot [DOF 5: Roll — X-axis ±90°]
 *                                           └── endEffector
 *                                               ├── leftFinger  [DOF 6: gripper ±]
 *                                               └── rightFinger [DOF 6: gripper ∓]
 *
 * Joint rotations use Three.js Euler angles applied to pivot Group transforms.
 * All pivot Groups are positioned at the JOINT ORIGIN so rotation happens around
 * the correct anatomical axis.
 */

class RobotArmModel {
  constructor(scene) {
    this.scene = scene;
    this.designProfile = 'kukaIndustrial';

    // ── Joint pivot groups (controlled externally) ──────────────────────────
    this.pivots = {
      base:       null,   // Yaw
      shoulder:   null,   // Pitch
      elbow:      null,   // Pitch
      wristPitch: null,   // Pitch
      wristRoll:  null,   // Roll
      gripLeft:   null,   // Gripper finger
      gripRight:  null,
    };

    // ── Physical joint limits (radians) ────────────────────────────────────
    this.limits = {
      base:       { min: -Math.PI,     max:  Math.PI      },
      shoulder:   { min: -Math.PI/2,   max:  Math.PI/3    },
      elbow:      { min:  0,           max:  5*Math.PI/6  },
      wristPitch: { min: -Math.PI/2,   max:  Math.PI/2    },
      wristRoll:  { min: -Math.PI/2,   max:  Math.PI/2    },
      gripper:    { min:  0,           max:  0.18         },
    };

    // ── LED mesh references (for dynamic color changes) ─────────────────────
    this.leds = [];

    // ── Hydraulic piston references (animated cosmetically) ────────────────
    this.pistons = [];

    // ── End-effector + pick-place object refs ──────────────────────────────
    this.endEffector = null;
    this.pickObject = null;
    this.pickState = {
      attached: false,
      pickupDistance: 1.08,
      pickupHorizontalDistance: 0.66,
      pickupVerticalDistance: 0.94,
      attachGripperThreshold: 0.26,
      releaseGripperThreshold: 0.45,
      floorY: 0.12,
      arenaRadius: 4.1
    };
    this.pickObjectSize = 0.36;
    this.pickObjectHalfHeight = this.pickObjectSize / 2;
    this.pickSpawn = new THREE.Vector3(0.95, this.pickState.floorY + this.pickObjectHalfHeight, -0.85);

    // Reusable vectors to avoid per-frame allocations.
    this._tmpEffectorPos = new THREE.Vector3();
    this._tmpObjectPos = new THREE.Vector3();
    this._tmpGripLeftPos = new THREE.Vector3();
    this._tmpGripRightPos = new THREE.Vector3();
    this._tmpGrabPos = new THREE.Vector3();

    // ── Material palette ───────────────────────────────────────────────────
    this._buildMaterials();
  }

  // ─── Materials ─────────────────────────────────────────────────────────────

  _buildMaterials() {
    const M = THREE.MeshStandardMaterial;

    // Primary structural metal (dark charcoal-blue)
    this.matArm = new M({ color: 0x1c2535, metalness: 0.85, roughness: 0.25 });

    // Secondary accent panels (slightly lighter)
    this.matPanel = new M({ color: 0x2a3a50, metalness: 0.75, roughness: 0.35 });

    // Heavy base (darker, more matte)
    this.matBase = new M({ color: 0x111822, metalness: 0.7, roughness: 0.45 });

    // Joint spheres (polished chrome)
    this.matJoint = new M({ color: 0x3a4a5a, metalness: 0.95, roughness: 0.1 });

    // Industrial safety orange (accent stripes, warning bands)
    this.matAccent = new M({
      color: 0xff5500, metalness: 0.4, roughness: 0.5,
      emissive: 0xff2200, emissiveIntensity: 0.25
    });

    // Cyan emissive LED (joint rings)
    this.matLED = new M({
      color: 0x00e5ff, metalness: 0.1, roughness: 0.8,
      emissive: 0x00e5ff, emissiveIntensity: 1.2
    });

    // LED ring dim state
    this.matLEDDim = new M({
      color: 0x003344, metalness: 0.1, roughness: 0.8,
      emissive: 0x001a22, emissiveIntensity: 0.1
    });

    // Gripper fingers (active orange glow when closed)
    this.matGripper = new M({
      color: 0x2a3545, metalness: 0.8, roughness: 0.25,
      emissive: 0x001a33, emissiveIntensity: 0.1
    });

    // Ground / platform matte
    this.matGround = new M({ color: 0x080c14, metalness: 0.1, roughness: 0.9 });

    // Glow overlay (additive blending — no depthWrite)
    this.matGlow = new THREE.MeshBasicMaterial({
      color: 0x00e5ff, transparent: true, opacity: 0.08,
      blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.FrontSide
    });

    this.matGlowOrange = new THREE.MeshBasicMaterial({
      color: 0xff6600, transparent: true, opacity: 0.12,
      blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.FrontSide
    });

    // Advanced shell materials
    this.matTitanium = new M({ color: 0x7f93a9, metalness: 0.92, roughness: 0.16 });
    this.matCarbon = new M({ color: 0x171d27, metalness: 0.45, roughness: 0.55 });
    this.matWarning = new M({
      color: 0xf8a111, metalness: 0.35, roughness: 0.42,
      emissive: 0x3f1900, emissiveIntensity: 0.25
    });

    this._applyDesignTheme();
  }

  _applyDesignTheme() {
    if (this.designProfile === 'kukaIndustrial') {
      // Neo-industrial palette: ivory shells + graphite mechanics + signal red accents.
      this.matArm.color.setHex(0xd8dde3);
      this.matArm.metalness = 0.72;
      this.matArm.roughness = 0.20;

      this.matPanel.color.setHex(0x29313b);
      this.matPanel.metalness = 0.82;
      this.matPanel.roughness = 0.26;

      this.matBase.color.setHex(0x141a22);
      this.matBase.metalness = 0.72;
      this.matBase.roughness = 0.38;

      this.matAccent.color.setHex(0xbe1f2e);
      this.matAccent.emissive.setHex(0x3a0b11);
      this.matAccent.emissiveIntensity = 0.18;

      this.matLED.color.setHex(0x7ff2ff);
      this.matLED.emissive.setHex(0x45e8ff);
      this.matLED.emissiveIntensity = 0.95;

      this.matGripper.color.setHex(0x20262f);
      this.matGripper.emissive.setHex(0x0a1016);
      this.matGripper.emissiveIntensity = 0.07;

      this.matTitanium.color.setHex(0xb6bec8);
      this.matTitanium.metalness = 0.90;
      this.matTitanium.roughness = 0.15;

      this.matCarbon.color.setHex(0x0f141c);
      this.matCarbon.metalness = 0.50;
      this.matCarbon.roughness = 0.50;

      this.matWarning.color.setHex(0xde3f4f);
      this.matWarning.emissive.setHex(0x4a131a);
      this.matWarning.emissiveIntensity = 0.14;
      return;
    }

    if (this.designProfile === 'hyperion') {
      // Hyperion X-series: black ceramic + titanium + plasma cyan.
      this.matArm.color.setHex(0x96a8bd);
      this.matArm.metalness = 0.86;
      this.matArm.roughness = 0.16;

      this.matPanel.color.setHex(0x0b121c);
      this.matPanel.metalness = 0.68;
      this.matPanel.roughness = 0.30;

      this.matBase.color.setHex(0x070b12);
      this.matBase.metalness = 0.64;
      this.matBase.roughness = 0.34;

      this.matAccent.color.setHex(0x0ad9ff);
      this.matAccent.emissive.setHex(0x025f74);
      this.matAccent.emissiveIntensity = 0.42;

      this.matLED.color.setHex(0x73fbff);
      this.matLED.emissive.setHex(0x50f7ff);
      this.matLED.emissiveIntensity = 1.55;

      this.matGripper.color.setHex(0x15202e);
      this.matGripper.emissive.setHex(0x00384d);
      this.matGripper.emissiveIntensity = 0.28;

      this.matTitanium.color.setHex(0xdbe5f2);
      this.matTitanium.metalness = 0.94;
      this.matTitanium.roughness = 0.10;

      this.matCarbon.color.setHex(0x060a10);
      this.matCarbon.metalness = 0.56;
      this.matCarbon.roughness = 0.42;

      this.matWarning.color.setHex(0x15d8ff);
      this.matWarning.emissive.setHex(0x05657d);
      this.matWarning.emissiveIntensity = 0.30;
      return;
    }

    if (this.designProfile === 'elite') {
      // Elite cobot palette: ceramic white + slate carbon + icy cyan accents.
      this.matArm.color.setHex(0xd8e4f2);
      this.matArm.metalness = 0.72;
      this.matArm.roughness = 0.19;

      this.matPanel.color.setHex(0x1b2633);
      this.matPanel.metalness = 0.66;
      this.matPanel.roughness = 0.34;

      this.matBase.color.setHex(0x101922);
      this.matBase.metalness = 0.58;
      this.matBase.roughness = 0.40;

      this.matAccent.color.setHex(0x00bdf0);
      this.matAccent.emissive.setHex(0x00445f);
      this.matAccent.emissiveIntensity = 0.30;

      this.matLED.color.setHex(0x6df3ff);
      this.matLED.emissive.setHex(0x45eaff);
      this.matLED.emissiveIntensity = 1.35;

      this.matGripper.color.setHex(0x2a3b4e);
      this.matGripper.emissive.setHex(0x00253b);
      this.matGripper.emissiveIntensity = 0.18;

      this.matTitanium.color.setHex(0xc8d4e2);
      this.matTitanium.metalness = 0.88;
      this.matTitanium.roughness = 0.14;

      this.matCarbon.color.setHex(0x111821);
      this.matCarbon.metalness = 0.50;
      this.matCarbon.roughness = 0.50;

      this.matWarning.color.setHex(0x19d1ff);
      this.matWarning.emissive.setHex(0x03495f);
      this.matWarning.emissiveIntensity = 0.24;
    }
  }

  // ─── Scene Construction ───────────────────────────────────────────────────

  /** Build the entire arm and add it to the Three.js scene */
  build() {
    this._buildEnvironment();
    this._buildArm();
    this._buildPickObject();
    return this;
  }

  // ─── Environment ─────────────────────────────────────────────────────────

  _buildEnvironment() {
    // ── Ground plate ────────────────────────────────────────────────────────
    const groundGeo = new THREE.CylinderGeometry(4.5, 4.5, 0.08, 64);
    const ground = new THREE.Mesh(groundGeo, this.matGround);
    ground.receiveShadow = true;
    ground.position.y = -0.04;
    this.scene.add(ground);

    // ── Grid lines (holographic floor grid) ──────────────────────────────────
    const grid = new THREE.GridHelper(9, 18, 0x004466, 0x002233);
    grid.position.y = 0.001;
    grid.material.transparent = true;
    grid.material.opacity = 0.6;
    this.scene.add(grid);

    // ── Outer ring accent ────────────────────────────────────────────────────
    const ringGeo = new THREE.TorusGeometry(4.5, 0.03, 8, 64);
    const ring = new THREE.Mesh(ringGeo, this.matAccent);
    ring.rotation.x = Math.PI / 2;
    ring.position.y = 0.02;
    this.scene.add(ring);

    // ── Corner direction markers ─────────────────────────────────────────────
    const markerGeo = new THREE.BoxGeometry(0.08, 0.12, 0.08);
    [0, 1, 2, 3].forEach(i => {
      const angle = i * Math.PI / 2;
      const m = new THREE.Mesh(markerGeo, this.matLED);
      m.position.set(Math.cos(angle) * 4.2, 0.06, Math.sin(angle) * 4.2);
      this.scene.add(m);
    });

    if (this.designProfile !== 'classic') {
      const pedestalGeo = new THREE.CylinderGeometry(1.35, 1.55, 0.24, 12);
      const pedestal = new THREE.Mesh(pedestalGeo, this.matCarbon);
      pedestal.position.y = 0.12;
      pedestal.receiveShadow = true;
      this.scene.add(pedestal);

      if (this.designProfile === 'kukaIndustrial') {
        // Subtle industrial turntable without sci-fi glow clutter.
        const trackGeo = new THREE.TorusGeometry(1.65, 0.02, 8, 64);
        const track = new THREE.Mesh(trackGeo, this.matPanel);
        track.rotation.x = Math.PI / 2;
        track.position.y = 0.135;
        this.scene.add(track);
        return;
      }

      const holoRingGeo = new THREE.TorusGeometry(1.7, 0.014, 8, 72);
      const holoRing = new THREE.Mesh(holoRingGeo, this.matGlow.clone());
      holoRing.rotation.x = Math.PI / 2;
      holoRing.position.y = 0.19;
      this.scene.add(holoRing);

      if (this.designProfile === 'hyperion') {
        const ring2 = new THREE.Mesh(new THREE.TorusGeometry(2.2, 0.012, 8, 72), this.matGlow.clone());
        ring2.rotation.x = Math.PI / 2;
        ring2.position.y = 0.11;
        this.scene.add(ring2);

        const beaconGeo = new THREE.CylinderGeometry(0.03, 0.03, 0.28, 10);
        for (let i = 0; i < 8; i++) {
          const a = (i / 8) * Math.PI * 2;
          const b = new THREE.Mesh(beaconGeo, this.matLED.clone());
          b.position.set(Math.cos(a) * 2.25, 0.22, Math.sin(a) * 2.25);
          this.scene.add(b);
          this.leds.push(b);
        }
      }
    }
  }

  // ─── Arm Hierarchy ───────────────────────────────────────────────────────

  _buildArm() {
    const armRoot = new THREE.Group();
    this.scene.add(armRoot);
    this.armRoot = armRoot;

    // ══════════════════════════════════════════════════════════════════════
    // 1. BASE PLATFORM
    // ══════════════════════════════════════════════════════════════════════
    const base = this._buildBase();
    armRoot.add(base.group);

    // Pivot for base YAW rotation (rotates around Y axis)
    const basePivot = new THREE.Group();
    basePivot.position.y = base.height; // top of base
    base.group.add(basePivot);
    this.pivots.base = basePivot;

    // ══════════════════════════════════════════════════════════════════════
    // 2. LOWER BODY (turret body above base)
    // ══════════════════════════════════════════════════════════════════════
    const lower = this._buildLowerBody();
    basePivot.add(lower.group);
    this.lowerBodyGroup = lower.group;

    // Shoulder pivot (Z-axis rotation = forward pitch)
    const shoulderPivot = new THREE.Group();
    shoulderPivot.position.y = lower.height; // top of lower body
    lower.group.add(shoulderPivot);
    this.pivots.shoulder = shoulderPivot;

    // ══════════════════════════════════════════════════════════════════════
    // 3. UPPER ARM
    // ══════════════════════════════════════════════════════════════════════
    const UPPER_ARM_LEN = 2.0;
    const upperArm = this._buildArmSegment(UPPER_ARM_LEN, 0.14, 0.11, 'upper');
    shoulderPivot.add(upperArm.group);
    this.upperArmGroup = upperArm.group;

    // LED ring at shoulder joint
    this._addJointRing(shoulderPivot, 0.30);

    // Elbow pivot
    const elbowPivot = new THREE.Group();
    elbowPivot.position.y = UPPER_ARM_LEN;
    upperArm.group.add(elbowPivot);
    this.pivots.elbow = elbowPivot;

    // ══════════════════════════════════════════════════════════════════════
    // 4. FOREARM
    // ══════════════════════════════════════════════════════════════════════
    const FOREARM_LEN = 1.6;
    const forearm = this._buildArmSegment(FOREARM_LEN, 0.11, 0.09, 'lower');
    elbowPivot.add(forearm.group);
    this.forearmGroup = forearm.group;

    this._addJointRing(elbowPivot, 0.25);
    this._addJointSphere(elbowPivot, 0.22);

    // Wrist pitch pivot
    const wristPitchPivot = new THREE.Group();
    wristPitchPivot.position.y = FOREARM_LEN;
    forearm.group.add(wristPitchPivot);
    this.pivots.wristPitch = wristPitchPivot;

    // Wrist roll pivot (child of pitch, independent axis)
    const wristRollPivot = new THREE.Group();
    wristPitchPivot.add(wristRollPivot);
    this.pivots.wristRoll = wristRollPivot;

    this._addJointRing(wristPitchPivot, 0.20);
    this._addJointSphere(wristPitchPivot, 0.18);

    // ══════════════════════════════════════════════════════════════════════
    // 5. WRIST HOUSING + END EFFECTOR
    // ══════════════════════════════════════════════════════════════════════
    const wrist = this._buildWristHousing();
    wristRollPivot.add(wrist.group);
    this.endEffector = wrist.group;
    this.wristGroup = wrist.group;

    // Gripper
    const { gripLeft, gripRight } = this._buildGripper();
    wrist.group.add(gripLeft.group);
    wrist.group.add(gripRight.group);
    this.pivots.gripLeft  = gripLeft.group;
    this.pivots.gripRight = gripRight.group;

    // Gripper light (dynamic color based on state)
    this.gripperLight = new THREE.PointLight(0x00ffff, 0.4, 1.2);
    this.gripperLight.position.y = 0.25;
    wrist.group.add(this.gripperLight);

    if (this.designProfile !== 'classic') {
      this._buildAdvancedAddons(base.group, shoulderPivot, elbowPivot, wrist.group);
    }
  }

  /** Build one movable object for grab-and-place simulation */
  _buildPickObject() {
    const group = new THREE.Group();

    const crateGeo = new THREE.BoxGeometry(this.pickObjectSize, this.pickObjectSize, this.pickObjectSize);
    const crateMat = new THREE.MeshStandardMaterial({
      color: 0x365f8f,
      metalness: 0.35,
      roughness: 0.45,
      emissive: 0x0b1528,
      emissiveIntensity: 0.55
    });
    const crate = new THREE.Mesh(crateGeo, crateMat);
    crate.castShadow = true;
    crate.receiveShadow = true;
    group.add(crate);

    const edgeGeo = new THREE.EdgesGeometry(crateGeo);
    const edgeMat = new THREE.LineBasicMaterial({ color: 0x00e5ff });
    const edges = new THREE.LineSegments(edgeGeo, edgeMat);
    group.add(edges);

    group.position.copy(this.pickSpawn);
    this.scene.add(group);
    this.pickObject = group;
  }

  // ─── Component Builders ───────────────────────────────────────────────────

  /** Base platform: heavy octagonal disk + center column */
  _buildBase() {
    if (this.designProfile === 'kukaIndustrial') {
      const group = new THREE.Group();

      const plinth = new THREE.Mesh(new THREE.CylinderGeometry(0.84, 0.94, 0.10, 28), this.matBase);
      plinth.position.y = 0.05;
      plinth.castShadow = true;
      plinth.receiveShadow = true;
      group.add(plinth);

      const chassis = new THREE.Mesh(new THREE.BoxGeometry(0.62, 0.34, 0.56), this.matArm);
      chassis.position.y = 0.24;
      chassis.castShadow = true;
      group.add(chassis);

      const shoulderBox = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.22, 0.36), this.matPanel);
      shoulderBox.position.y = 0.48;
      shoulderBox.castShadow = true;
      group.add(shoulderBox);

      const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.30, 0.14, 20), this.matPanel);
      turret.position.y = 0.66;
      turret.castShadow = true;
      group.add(turret);

      const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.17, 0.20, 0.24, 18), this.matArm);
      mast.position.y = 0.85;
      mast.castShadow = true;
      group.add(mast);

      const face = new THREE.Mesh(new THREE.BoxGeometry(0.20, 0.12, 0.02), this.matAccent);
      face.position.set(0, 0.24, 0.29);
      group.add(face);

      const trim = new THREE.Mesh(new THREE.TorusGeometry(0.31, 0.010, 8, 36), this.matWarning);
      trim.rotation.x = Math.PI / 2;
      trim.position.y = 0.68;
      group.add(trim);

      return { group, height: 0.97 };
    }

    if (this.designProfile === 'hyperion') {
      const group = new THREE.Group();

      const tier1 = new THREE.Mesh(new THREE.CylinderGeometry(1.05, 1.18, 0.16, 10), this.matBase);
      tier1.position.y = 0.08;
      tier1.castShadow = true;
      tier1.receiveShadow = true;
      group.add(tier1);

      const tier2 = new THREE.Mesh(new THREE.CylinderGeometry(0.78, 0.90, 0.14, 10), this.matCarbon);
      tier2.position.y = 0.22;
      tier2.castShadow = true;
      group.add(tier2);

      const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.34, 0.40, 0.44, 14), this.matArm);
      neck.position.y = 0.50;
      neck.castShadow = true;
      group.add(neck);

      const armorRing = new THREE.Mesh(new THREE.TorusGeometry(0.92, 0.03, 10, 48), this.matWarning);
      armorRing.rotation.x = Math.PI / 2;
      armorRing.position.y = 0.16;
      group.add(armorRing);

      for (let i = 0; i < 10; i++) {
        const a = (i / 10) * Math.PI * 2;
        const fin = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.22, 0.34), this.matTitanium);
        fin.position.set(Math.cos(a) * 0.68, 0.27, Math.sin(a) * 0.68);
        fin.rotation.y = a;
        group.add(fin);
      }

      this._addGlowRing(group, 0.48, 0.58);
      return { group, height: 0.72 };
    }

    const group = new THREE.Group();

    // Main plate (octagonal = CylinderGeometry with 8 segments)
    const plateGeo = new THREE.CylinderGeometry(0.8, 0.9, 0.18, 8);
    const plate = new THREE.Mesh(plateGeo, this.matBase);
    plate.position.y = 0.09;
    plate.castShadow = true;
    plate.receiveShadow = true;
    group.add(plate);

    // Orange safety stripe (thin band around base plate)
    const stripeGeo = new THREE.TorusGeometry(0.85, 0.025, 8, 8);
    const stripe = new THREE.Mesh(stripeGeo, this.matAccent);
    stripe.rotation.x = Math.PI / 2;
    stripe.position.y = 0.15;
    group.add(stripe);

    // Center column (mounting post)
    const colGeo = new THREE.CylinderGeometry(0.28, 0.35, 0.38, 16);
    const col = new THREE.Mesh(colGeo, this.matArm);
    col.position.y = 0.37;
    col.castShadow = true;
    group.add(col);

    // Mounting bolt details (8 small cylinders around perimeter)
    for (let i = 0; i < 8; i++) {
      const angle = (i / 8) * Math.PI * 2;
      const boltGeo = new THREE.CylinderGeometry(0.025, 0.025, 0.05, 6);
      const bolt = new THREE.Mesh(boltGeo, this.matJoint);
      bolt.position.set(Math.cos(angle) * 0.68, 0.18, Math.sin(angle) * 0.68);
      group.add(bolt);
    }

    // LED ring on base
    this._addGlowRing(group, 0.32, 0.50);

    return { group, height: 0.55 };
  }

  /** Turret lower body (between base and shoulder) */
  _buildLowerBody() {
    if (this.designProfile === 'kukaIndustrial') {
      const group = new THREE.Group();
      const height = 0.70;

      const core = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.19, height, 18), this.matArm);
      core.position.y = height / 2;
      core.castShadow = true;
      group.add(core);

      const belt = new THREE.Mesh(new THREE.CylinderGeometry(0.23, 0.23, 0.08, 20), this.matPanel);
      belt.position.y = height * 0.36;
      belt.castShadow = true;
      group.add(belt);

      const crown = new THREE.Mesh(new THREE.BoxGeometry(0.48, 0.14, 0.24), this.matPanel);
      crown.position.y = height - 0.04;
      crown.castShadow = true;
      group.add(crown);

      const hubGeo = new THREE.CylinderGeometry(0.095, 0.095, 0.10, 16);
      [-1, 1].forEach((side) => {
        const hub = new THREE.Mesh(hubGeo, this.matTitanium);
        hub.rotation.z = Math.PI / 2;
        hub.position.set(side * 0.26, height - 0.04, 0);
        group.add(hub);
      });

      const braceGeo = new THREE.BoxGeometry(0.08, 0.30, 0.10);
      [-1, 1].forEach((side) => {
        const brace = new THREE.Mesh(braceGeo, this.matCarbon);
        brace.position.set(side * 0.12, 0.22, -0.08);
        group.add(brace);
      });

      return { group, height };
    }

    if (this.designProfile === 'hyperion') {
      const group = new THREE.Group();
      const height = 0.64;

      const core = new THREE.Mesh(new THREE.BoxGeometry(0.52, height, 0.46), this.matArm);
      core.position.y = height / 2;
      core.castShadow = true;
      group.add(core);

      const frontPanel = new THREE.Mesh(new THREE.BoxGeometry(0.44, height * 0.82, 0.06), this.matPanel);
      frontPanel.position.set(0, height / 2, 0.26);
      group.add(frontPanel);

      const backPanel = frontPanel.clone();
      backPanel.position.z = -0.26;
      group.add(backPanel);

      const sideCylinderGeo = new THREE.CylinderGeometry(0.08, 0.08, height * 0.9, 12);
      [-1, 1].forEach(side => {
        const col = new THREE.Mesh(sideCylinderGeo, this.matTitanium);
        col.position.set(side * 0.30, height / 2, 0);
        group.add(col);
      });

      return { group, height };
    }

    const group = new THREE.Group();
    const height = 0.55;

    // Main housing
    const houseGeo = new THREE.CylinderGeometry(0.22, 0.28, height, 8);
    const house = new THREE.Mesh(houseGeo, this.matArm);
    house.position.y = height / 2;
    house.castShadow = true;
    group.add(house);

    // Side rib panels (structural reinforcement look)
    for (let i = 0; i < 4; i++) {
      const angle = i * Math.PI / 2 + Math.PI / 4;
      const ribGeo = new THREE.BoxGeometry(0.06, height * 0.8, 0.04);
      const rib = new THREE.Mesh(ribGeo, this.matPanel);
      rib.position.set(Math.cos(angle) * 0.22, height / 2, Math.sin(angle) * 0.22);
      rib.rotation.y = angle;
      group.add(rib);
    }

    return { group, height };
  }

  /**
   * Generic arm segment: a tapered cylinder with side panels and decorative hardware.
   * @param length    - segment length in world units
   * @param radTop    - cylinder radius at top
   * @param radBot    - cylinder radius at bottom
   * @param variant   - 'upper' or 'lower' (affects detail placement)
   */
  _buildArmSegment(length, radTop, radBot, variant) {
    const group = new THREE.Group();

    if (this.designProfile === 'kukaIndustrial') {
      if (variant === 'upper') {
        const shell = new THREE.Mesh(new THREE.BoxGeometry(0.24, length * 0.88, 0.18), this.matArm);
        shell.position.y = length * 0.50;
        shell.castShadow = true;
        group.add(shell);

        const sideBladeGeo = new THREE.BoxGeometry(0.022, length * 0.78, 0.10);
        [-1, 1].forEach((side) => {
          const blade = new THREE.Mesh(sideBladeGeo, this.matPanel);
          blade.position.set(side * 0.13, length * 0.52, 0);
          group.add(blade);
        });

        const ribGeo = new THREE.BoxGeometry(0.18, 0.026, 0.03);
        for (let i = 0; i < 5; i++) {
          const rib = new THREE.Mesh(ribGeo, this.matAccent);
          rib.position.set(0, 0.24 + i * ((length - 0.44) / 4), 0.09);
          group.add(rib);
        }

        const capA = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.12, 18), this.matPanel);
        capA.position.y = 0.12;
        group.add(capA);

        const capB = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.12, 18), this.matPanel);
        capB.position.y = length - 0.10;
        group.add(capB);

        const actuator = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, length * 0.66, 10), this.matCarbon);
        actuator.position.set(-0.14, length * 0.48, 0.06);
        actuator.rotation.z = 0.22;
        group.add(actuator);
        this.pistons.push(actuator);
      } else {
        const shell = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.10, length, 20), this.matArm);
        shell.position.y = length / 2;
        shell.castShadow = true;
        group.add(shell);

        const panelA = new THREE.Mesh(new THREE.BoxGeometry(0.08, length * 0.80, 0.05), this.matPanel);
        panelA.position.set(0.11, length * 0.50, 0.02);
        group.add(panelA);

        const panelB = panelA.clone();
        panelB.position.x = -0.11;
        panelB.position.z = -0.02;
        group.add(panelB);

        const collarA = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.13, 0.14, 18), this.matPanel);
        collarA.position.y = 0.12;
        group.add(collarA);

        const collarB = collarA.clone();
        collarB.position.y = length - 0.12;
        group.add(collarB);

        const conduit = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.028, length * 0.72, 12), this.matCarbon);
        conduit.position.set(-0.15, length * 0.50, 0.05);
        conduit.rotation.z = -0.20;
        group.add(conduit);
      }

      const led = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.012, 0.012), this.matLED.clone());
      led.position.set(0.12, length * 0.72, 0.07);
      group.add(led);
      this.leds.push(led);

      return { group, length };
    }

    if (this.designProfile === 'hyperion') {
      const coreGeo = new THREE.BoxGeometry(radTop * 2.1, length, radTop * 1.55);
      const core = new THREE.Mesh(coreGeo, this.matArm);
      core.position.y = length / 2;
      core.castShadow = true;
      group.add(core);

      const shellGeo = new THREE.CylinderGeometry(radTop * 1.45, radBot * 1.45, length * 0.94, 8, 1, true);
      const shell = new THREE.Mesh(shellGeo, this.matCarbon);
      shell.position.y = length * 0.52;
      group.add(shell);

      const railGeo = new THREE.BoxGeometry(0.035, length * 0.86, 0.03);
      [-1, 1].forEach(side => {
        const rail = new THREE.Mesh(railGeo, this.matTitanium);
        rail.position.set(side * (radTop * 1.25), length * 0.52, radTop * 0.78);
        group.add(rail);
      });

      const sleeveGeo = new THREE.CylinderGeometry(radTop * 1.55, radTop * 1.55, 0.10, 14);
      const sleeveA = new THREE.Mesh(sleeveGeo, this.matPanel);
      sleeveA.position.y = 0.18;
      group.add(sleeveA);
      const sleeveB = sleeveA.clone();
      sleeveB.position.y = Math.max(0.24, length - 0.16);
      group.add(sleeveB);

      if (variant === 'upper') {
        const pistonGeo = new THREE.CylinderGeometry(0.035, 0.035, length * 0.58, 10);
        [-1, 1].forEach((side) => {
          const piston = new THREE.Mesh(pistonGeo, this.matJoint);
          piston.position.set(side * (radTop * 1.55), length * 0.46, 0.02);
          piston.rotation.z = side * 0.12;
          group.add(piston);
          this.pistons.push(piston);
        });
      }

      const nodeGeo = new THREE.BoxGeometry(0.02, 0.02, 0.02);
      const nodeCount = Math.max(4, Math.floor(length / 0.30));
      for (let i = 0; i < nodeCount; i++) {
        const node = new THREE.Mesh(nodeGeo, this.matLED.clone());
        node.position.set(0, 0.18 + i * ((length - 0.35) / (nodeCount - 1)), -radTop * 0.86);
        group.add(node);
        this.leds.push(node);
      }

      return { group, length };
    }

    // Main structural tube
    const tubeGeo = new THREE.CylinderGeometry(radTop, radBot, length, 12);
    const tube = new THREE.Mesh(tubeGeo, this.matArm);
    tube.position.y = length / 2;
    tube.castShadow = true;
    group.add(tube);

    // Side structural channels (I-beam look)
    const chanH = length * 0.85;
    const chanOffset = radTop * 1.3;
    [-1, 1].forEach(side => {
      const chanGeo = new THREE.BoxGeometry(0.04, chanH, radTop * 0.9);
      const chan = new THREE.Mesh(chanGeo, this.matPanel);
      chan.position.set(side * chanOffset, length / 2, 0);
      group.add(chan);
    });

    // Accent safety stripe near bottom of segment
    const accentGeo = new THREE.CylinderGeometry(radBot + 0.02, radBot + 0.02, 0.04, 12);
    const accent = new THREE.Mesh(accentGeo, this.matAccent);
    accent.position.y = 0.12;
    group.add(accent);

    // Hydraulic piston (decorative, cosmetically animated)
    if (variant === 'upper') {
      const pistonGeo = new THREE.CylinderGeometry(0.04, 0.04, length * 0.6, 8);
      const piston = new THREE.Mesh(pistonGeo, this.matJoint);
      piston.position.set(chanOffset + 0.08, length * 0.35, 0);
      piston.rotation.z = 0.12;
      group.add(piston);
      this.pistons.push(piston);

      // Piston rod (thinner)
      const rodGeo = new THREE.CylinderGeometry(0.02, 0.02, length * 0.3, 6);
      const rod = new THREE.Mesh(rodGeo, this.matArm);
      rod.position.set(chanOffset + 0.08, length * 0.75, 0);
      rod.rotation.z = 0.12;
      group.add(rod);
    }

    // Inline LED strip
    const ledCount = Math.floor(length / 0.35);
    for (let i = 0; i < ledCount; i++) {
      const ledGeo = new THREE.BoxGeometry(0.025, 0.025, 0.025);
      const led = new THREE.Mesh(ledGeo, this.matLED.clone());
      led.position.set(-(radTop + 0.06), 0.25 + i * 0.35, 0);
      group.add(led);
      this.leds.push(led);
    }

    if (this.designProfile !== 'classic') {
      // Carbon shell over each segment for a heavier exoskeleton look.
      const shellGeo = new THREE.CylinderGeometry(radTop + 0.03, radBot + 0.03, length * 0.88, 10, 1, true);
      const shell = new THREE.Mesh(shellGeo, this.matCarbon);
      shell.position.y = length * 0.52;
      group.add(shell);

      // Warning band clamps at both ends.
      const clampGeo = new THREE.TorusGeometry(radBot + 0.045, 0.012, 8, 32);
      const clampA = new THREE.Mesh(clampGeo, this.matWarning);
      clampA.rotation.x = Math.PI / 2;
      clampA.position.y = 0.22;
      group.add(clampA);

      const clampB = clampA.clone();
      clampB.position.y = Math.max(0.3, length - 0.20);
      group.add(clampB);
    }

    return { group, length };
  }

  /** Wrist housing: compact cube-like assembly */
  _buildWristHousing() {
    if (this.designProfile === 'kukaIndustrial') {
      const group = new THREE.Group();

      const drum = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.14, 0.22, 16), this.matArm);
      drum.position.y = 0.12;
      drum.castShadow = true;
      group.add(drum);

      const head = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.16, 0.20), this.matPanel);
      head.position.y = 0.30;
      head.castShadow = true;
      group.add(head);

      const toolTube = new THREE.Mesh(new THREE.CylinderGeometry(0.060, 0.070, 0.24, 16), this.matTitanium);
      toolTube.position.y = 0.47;
      group.add(toolTube);

      const lockRing = new THREE.Mesh(new THREE.TorusGeometry(0.14, 0.008, 8, 28), this.matWarning);
      lockRing.rotation.x = Math.PI / 2;
      lockRing.position.y = 0.30;
      group.add(lockRing);

      return { group, height: 0.52 };
    }

    if (this.designProfile === 'hyperion') {
      const group = new THREE.Group();

      const main = new THREE.Mesh(new THREE.SphereGeometry(0.16, 20, 18), this.matArm);
      main.position.y = 0.14;
      main.castShadow = true;
      group.add(main);

      const band = new THREE.Mesh(new THREE.TorusGeometry(0.20, 0.016, 8, 36), this.matTitanium);
      band.rotation.x = Math.PI / 2;
      band.position.y = 0.13;
      group.add(band);

      const mount = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.12, 14), this.matJoint);
      mount.position.y = 0.04;
      group.add(mount);

      for (let i = 0; i < 3; i++) {
        const a = (i / 3) * Math.PI * 2;
        const pod = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.10, 8), this.matLED.clone());
        pod.position.set(Math.cos(a) * 0.22, 0.18, Math.sin(a) * 0.22);
        pod.lookAt(0, 0.16, 0);
        group.add(pod);
        this.leds.push(pod);
      }

      return { group, height: 0.28 };
    }

    const group = new THREE.Group();

    // Main housing box
    const boxGeo = new THREE.BoxGeometry(0.22, 0.22, 0.22);
    const box = new THREE.Mesh(boxGeo, this.matArm);
    box.position.y = 0.11;
    box.castShadow = true;
    group.add(box);

    // Side accent panels
    const panelGeo = new THREE.BoxGeometry(0.02, 0.18, 0.18);
    [-1, 1].forEach(side => {
      const panel = new THREE.Mesh(panelGeo, this.matPanel);
      panel.position.set(side * 0.12, 0.11, 0);
      group.add(panel);
    });

    // Connector at bottom (where wrist meets forearm)
    const connGeo = new THREE.CylinderGeometry(0.12, 0.12, 0.06, 12);
    const conn = new THREE.Mesh(connGeo, this.matJoint);
    conn.position.y = 0.03;
    group.add(conn);

    if (this.designProfile !== 'classic') {
      const collarGeo = new THREE.TorusGeometry(0.17, 0.014, 8, 32);
      const collar = new THREE.Mesh(collarGeo, this.matTitanium);
      collar.rotation.x = Math.PI / 2;
      collar.position.y = 0.11;
      group.add(collar);

      const sensorGeo = new THREE.CylinderGeometry(0.018, 0.018, 0.08, 10);
      [-1, 1].forEach(side => {
        const sensor = new THREE.Mesh(sensorGeo, this.matLED.clone());
        sensor.rotation.z = side * 0.4;
        sensor.position.set(side * 0.16, 0.16, 0.09);
        group.add(sensor);
        this.leds.push(sensor);
      });
    }

    return { group, height: 0.22 };
  }

  /** Two-jaw parallel gripper (like a classic robot end effector) */
  _buildGripper() {
    if (this.designProfile === 'kukaIndustrial') {
      const makeJaw = (side) => {
        const g = new THREE.Group();

        const mount = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.08, 0.06), this.matPanel);
        mount.position.y = 0.14;
        g.add(mount);

        const finger = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.20, 0.06), this.matGripper);
        finger.position.y = 0.28;
        g.add(finger);

        const claw = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.026, 0.14, 10, 1, false, 0, Math.PI), this.matTitanium);
        claw.rotation.z = side * 1.57;
        claw.position.set(side * 0.014, 0.40, 0);
        g.add(claw);

        const tip = new THREE.Mesh(new THREE.BoxGeometry(0.010, 0.06, 0.05), this.matWarning);
        tip.position.set(side * -0.014, 0.43, 0);
        g.add(tip);

        g.position.x = side * 0.07;
        g.position.y = 0.26;
        return { group: g };
      };

      return { gripLeft: makeJaw(-1), gripRight: makeJaw(1) };
    }

    if (this.designProfile === 'hyperion') {
      const makeJaw = (side) => {
        const g = new THREE.Group();

        const root = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.08, 0.16), this.matGripper);
        root.position.y = 0.28;
        g.add(root);

        const arm = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.34, 0.10), this.matTitanium);
        arm.position.y = 0.50;
        g.add(arm);

        const blade = new THREE.Mesh(new THREE.ConeGeometry(0.038, 0.18, 8), this.matWarning);
        blade.rotation.z = side * (Math.PI / 2);
        blade.position.set(side * 0.02, 0.70, 0);
        g.add(blade);

        const sensor = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.022, 0.022), this.matLED.clone());
        sensor.position.set(side * -0.03, 0.60, 0.03);
        g.add(sensor);
        this.leds.push(sensor);

        g.position.x = side * 0.07;
        g.position.y = 0.12;
        return { group: g };
      };

      return { gripLeft: makeJaw(-1), gripRight: makeJaw(1) };
    }

    const makeJaw = (side) => {
      const g = new THREE.Group();

      // Finger base (thick square block)
      const baseGeo = new THREE.BoxGeometry(0.07, 0.06, 0.14);
      const base = new THREE.Mesh(baseGeo, this.matGripper);
      base.position.y = 0.27;
      g.add(base);

      // Finger extension (narrower, with tip)
      const fingerGeo = new THREE.BoxGeometry(0.055, 0.38, 0.10);
      const finger = new THREE.Mesh(fingerGeo, this.matGripper);
      finger.position.y = 0.52;
      g.add(finger);

      if (this.designProfile !== 'classic') {
        // Add claw-like curved tip for advanced end-effector look.
        const clawGeo = new THREE.CylinderGeometry(0.018, 0.032, 0.16, 10, 1, false, 0, Math.PI);
        const claw = new THREE.Mesh(clawGeo, this.matTitanium);
        claw.rotation.z = side * 1.57;
        claw.position.set(side * 0.02, 0.69, 0);
        g.add(claw);
      }

      // Fingertip pads (rubber pads for grip)
      const padGeo = new THREE.BoxGeometry(0.025, 0.12, 0.09);
      const pad = new THREE.Mesh(padGeo, this.matAccent);
      pad.position.set(side * (-0.015), 0.54, 0);
      g.add(pad);

      // LED indicator on finger
      const ledGeo = new THREE.BoxGeometry(0.02, 0.02, 0.02);
      const led = new THREE.Mesh(ledGeo, this.matLED.clone());
      led.position.set(side * (-0.03), 0.63, 0.03);
      g.add(led);
      this.leds.push(led);

      // Position finger on correct side
      g.position.x = side * 0.07;
      g.position.y = 0.12; // offset from wrist bottom

      return { group: g };
    };

    return { gripLeft: makeJaw(-1), gripRight: makeJaw(1) };
  }

  _buildAdvancedAddons(baseGroup, shoulderPivot, elbowPivot, wristGroup) {
    if (this.designProfile === 'kukaIndustrial') {
      const shoulderCap = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.28, 0.14, 20), this.matPanel);
      shoulderCap.rotation.z = Math.PI / 2;
      shoulderPivot.add(shoulderCap);

      const shoulderDisk = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.06, 18), this.matTitanium);
      shoulderDisk.rotation.z = Math.PI / 2;
      shoulderDisk.position.x = 0.02;
      shoulderPivot.add(shoulderDisk);

      const elbowCap = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.22, 0.12, 20), this.matPanel);
      elbowCap.rotation.z = Math.PI / 2;
      elbowPivot.add(elbowCap);

      const elbowDisk = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.05, 16), this.matTitanium);
      elbowDisk.rotation.z = Math.PI / 2;
      elbowPivot.add(elbowDisk);

      if (this.upperArmGroup) {
        const cableCurveA = new THREE.CatmullRomCurve3([
          new THREE.Vector3(0.08, 0.24, 0.08),
          new THREE.Vector3(0.30, 0.72, 0.24),
          new THREE.Vector3(0.22, 1.30, 0.28),
          new THREE.Vector3(0.06, 1.94, 0.10)
        ]);
        const cableA = new THREE.Mesh(new THREE.TubeGeometry(cableCurveA, 22, 0.011, 8, false), this.matCarbon);
        this.upperArmGroup.add(cableA);

        const cableCurveB = new THREE.CatmullRomCurve3([
          new THREE.Vector3(-0.08, 0.20, -0.02),
          new THREE.Vector3(-0.20, 0.70, 0.03),
          new THREE.Vector3(-0.13, 1.34, 0.05),
          new THREE.Vector3(-0.03, 1.95, -0.01)
        ]);
        const cableB = new THREE.Mesh(new THREE.TubeGeometry(cableCurveB, 20, 0.009, 8, false), this.matCarbon);
        this.upperArmGroup.add(cableB);
      }

      if (this.forearmGroup) {
        const braceGeo = new THREE.CylinderGeometry(0.012, 0.012, 1.28, 10);
        [-1, 1].forEach((side) => {
          const brace = new THREE.Mesh(braceGeo, this.matPanel);
          brace.position.set(side * 0.13, 0.74, 0.08);
          brace.rotation.z = side * 0.10;
          this.forearmGroup.add(brace);
        });
      }

      const wristCollar = new THREE.Mesh(new THREE.TorusGeometry(0.16, 0.008, 8, 30), this.matWarning);
      wristCollar.rotation.x = Math.PI / 2;
      wristCollar.position.y = 0.34;
      wristGroup.add(wristCollar);

      const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.10, 0.10, 0.05, 14), this.matPanel);
      flange.position.y = 0.28;
      wristGroup.add(flange);

      const boltGeo = new THREE.CylinderGeometry(0.012, 0.012, 0.025, 8);
      for (let i = 0; i < 8; i++) {
        const a = (i / 8) * Math.PI * 2;
        const bolt = new THREE.Mesh(boltGeo, this.matTitanium);
        bolt.position.set(Math.cos(a) * 0.42, 0.42, Math.sin(a) * 0.42);
        baseGroup.add(bolt);
      }
      return;
    }

    if (this.designProfile === 'hyperion') {
      const shoulderShell = new THREE.Mesh(new THREE.CylinderGeometry(0.40, 0.40, 0.20, 24), this.matTitanium);
      shoulderShell.rotation.z = Math.PI / 2;
      shoulderPivot.add(shoulderShell);

      const shoulderHalo = new THREE.Mesh(new THREE.TorusGeometry(0.46, 0.012, 8, 48), this.matLED.clone());
      shoulderHalo.rotation.x = Math.PI / 2;
      shoulderPivot.add(shoulderHalo);
      this.leds.push(shoulderHalo);

      const elbowShell = new THREE.Mesh(new THREE.CylinderGeometry(0.30, 0.30, 0.18, 20), this.matTitanium);
      elbowShell.rotation.z = Math.PI / 2;
      elbowPivot.add(elbowShell);

      if (this.upperArmGroup) {
        const cableCurve = new THREE.CatmullRomCurve3([
          new THREE.Vector3(0.24, 0.20, 0.12),
          new THREE.Vector3(0.32, 0.78, 0.26),
          new THREE.Vector3(0.21, 1.38, 0.21),
          new THREE.Vector3(0.08, 1.94, 0.10)
        ]);
        const cable = new THREE.Mesh(new THREE.TubeGeometry(cableCurve, 26, 0.02, 10, false), this.matCarbon);
        this.upperArmGroup.add(cable);
      }

      if (this.forearmGroup) {
        const trussGeo = new THREE.BoxGeometry(0.03, 1.52, 0.03);
        [-1, 1].forEach(side => {
          const truss = new THREE.Mesh(trussGeo, this.matTitanium);
          truss.position.set(side * 0.22, 0.80, 0.16);
          this.forearmGroup.add(truss);
        });
      }

      const wristGuard = new THREE.Mesh(new THREE.TorusGeometry(0.27, 0.013, 8, 40), this.matWarning);
      wristGuard.rotation.x = Math.PI / 2;
      wristGuard.position.y = 0.19;
      wristGroup.add(wristGuard);

      const antennaGeo = new THREE.CylinderGeometry(0.01, 0.01, 0.20, 8);
      for (let i = 0; i < 12; i++) {
        const a = (i / 12) * Math.PI * 2;
        const ant = new THREE.Mesh(antennaGeo, this.matTitanium);
        ant.position.set(Math.cos(a) * 0.62, 0.34, Math.sin(a) * 0.62);
        ant.rotation.y = a;
        baseGroup.add(ant);
      }
      return;
    }

    if (this.designProfile === 'elite') {
      // Cleaner, less-cluttered elite addon set.
      const shoulderCapGeo = new THREE.CylinderGeometry(0.30, 0.30, 0.14, 24);
      const shoulderCap = new THREE.Mesh(shoulderCapGeo, this.matTitanium);
      shoulderCap.rotation.z = Math.PI / 2;
      shoulderPivot.add(shoulderCap);

      const elbowCapGeo = new THREE.CylinderGeometry(0.20, 0.20, 0.12, 20);
      const elbowCap = new THREE.Mesh(elbowCapGeo, this.matTitanium);
      elbowCap.rotation.z = Math.PI / 2;
      elbowPivot.add(elbowCap);

      if (this.forearmGroup) {
        const spineGeo = new THREE.BoxGeometry(0.03, 1.35, 0.09);
        const spine = new THREE.Mesh(spineGeo, this.matTitanium);
        spine.position.set(0, 0.78, 0.18);
        this.forearmGroup.add(spine);
      }

      if (this.upperArmGroup) {
        const cableCurve = new THREE.CatmullRomCurve3([
          new THREE.Vector3(0.16, 0.22, 0.10),
          new THREE.Vector3(0.22, 0.72, 0.16),
          new THREE.Vector3(0.12, 1.30, 0.13),
          new THREE.Vector3(0.02, 1.88, 0.06)
        ]);
        const cableGeo = new THREE.TubeGeometry(cableCurve, 20, 0.013, 8, false);
        const cable = new THREE.Mesh(cableGeo, this.matCarbon);
        this.upperArmGroup.add(cable);
      }

      const wristHaloGeo = new THREE.TorusGeometry(0.22, 0.009, 8, 36);
      const wristHalo = new THREE.Mesh(wristHaloGeo, this.matLED.clone());
      wristHalo.rotation.x = Math.PI / 2;
      wristHalo.position.y = 0.18;
      wristGroup.add(wristHalo);
      this.leds.push(wristHalo);

      const baseFinGeo = new THREE.BoxGeometry(0.03, 0.14, 0.24);
      for (let i = 0; i < 6; i++) {
        const fin = new THREE.Mesh(baseFinGeo, this.matTitanium);
        const a = (i / 6) * Math.PI * 2;
        fin.position.set(Math.cos(a) * 0.46, 0.26, Math.sin(a) * 0.46);
        fin.rotation.y = a;
        baseGroup.add(fin);
      }
      return;
    }

    // Shoulder servo drum housing
    const drumGeo = new THREE.CylinderGeometry(0.36, 0.36, 0.18, 20);
    const drum = new THREE.Mesh(drumGeo, this.matTitanium);
    drum.rotation.z = Math.PI / 2;
    drum.position.y = 0.04;
    shoulderPivot.add(drum);

    // Elbow motor cover
    const elbowCoverGeo = new THREE.CylinderGeometry(0.26, 0.26, 0.16, 18);
    const elbowCover = new THREE.Mesh(elbowCoverGeo, this.matTitanium);
    elbowCover.rotation.z = Math.PI / 2;
    elbowPivot.add(elbowCover);

    // Twin forearm truss bars
    if (this.forearmGroup) {
      const trussGeo = new THREE.BoxGeometry(0.025, 1.45, 0.025);
      [-1, 1].forEach(side => {
        const truss = new THREE.Mesh(trussGeo, this.matTitanium);
        truss.position.set(side * 0.19, 0.82, 0.12);
        this.forearmGroup.add(truss);
      });
    }

    // Flexible cable harness from shoulder to forearm
    if (this.upperArmGroup) {
      const cableCurve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(0.18, 0.25, 0.10),
        new THREE.Vector3(0.24, 0.80, 0.22),
        new THREE.Vector3(0.18, 1.35, 0.18),
        new THREE.Vector3(0.06, 1.85, 0.08)
      ]);
      const cableGeo = new THREE.TubeGeometry(cableCurve, 24, 0.016, 8, false);
      const cable = new THREE.Mesh(cableGeo, this.matCarbon);
      this.upperArmGroup.add(cable);
    }

    // Wrist guard ring
    const guardGeo = new THREE.TorusGeometry(0.24, 0.012, 8, 32);
    const guard = new THREE.Mesh(guardGeo, this.matWarning);
    guard.rotation.x = Math.PI / 2;
    guard.position.y = 0.18;
    wristGroup.add(guard);

    // Base heat-sink fins
    const finGeo = new THREE.BoxGeometry(0.04, 0.18, 0.32);
    for (let i = 0; i < 8; i++) {
      const fin = new THREE.Mesh(finGeo, this.matTitanium);
      const a = (i / 8) * Math.PI * 2;
      fin.position.set(Math.cos(a) * 0.5, 0.27, Math.sin(a) * 0.5);
      fin.rotation.y = a;
      baseGroup.add(fin);
    }
  }

  // ─── Detail Helpers ───────────────────────────────────────────────────────

  /** Add a glowing LED ring (toroid) at a joint */
  _addJointRing(parent, radius) {
    const ringGeo = new THREE.TorusGeometry(radius, 0.022, 8, 32);
    const ring = new THREE.Mesh(ringGeo, this.matLED.clone());
    ring.rotation.x = Math.PI / 2;
    parent.add(ring);
    this.leds.push(ring);

    // Glow halo (additive blended, slightly larger)
    const haloGeo = new THREE.TorusGeometry(radius + 0.02, 0.05, 8, 32);
    const halo = new THREE.Mesh(haloGeo, this.matGlow.clone());
    halo.rotation.x = Math.PI / 2;
    parent.add(halo);
  }

  /** Add a chrome joint sphere */
  _addJointSphere(parent, radius) {
    const geo = new THREE.SphereGeometry(radius, 16, 16);
    const mesh = new THREE.Mesh(geo, this.matJoint);
    parent.add(mesh);

    // Glow halo
    const haloGeo = new THREE.SphereGeometry(radius + 0.05, 12, 12);
    const halo = new THREE.Mesh(haloGeo, this.matGlow.clone());
    parent.add(halo);
  }

  /** Emissive ring pulse light at top of base column */
  _addGlowRing(parent, yPos, radius) {
    const geo = new THREE.TorusGeometry(radius, 0.02, 8, 32);
    const mesh = new THREE.Mesh(geo, this.matLED.clone());
    mesh.rotation.x = Math.PI / 2;
    mesh.position.y = yPos;
    parent.add(mesh);
    this.leds.push(mesh);
  }

  // ─── Dynamic Visual Updates ───────────────────────────────────────────────

  /**
   * Update LED colors across the arm based on robot state.
   * @param {string} state - 'idle' | 'active' | 'gripping' | 'error'
   */
  setArmState(state) {
    const colors = {
      idle:     { color: 0x003344, emissive: 0x001122, intensity: 0.4 },
      active:   { color: 0x00e5ff, emissive: 0x00e5ff, intensity: 1.2 },
      gripping: { color: 0xff6600, emissive: 0xff3300, intensity: 1.5 },
      error:    { color: 0xff2200, emissive: 0xff0000, intensity: 2.0 },
    };
    const cfg = colors[state] || colors.idle;

    this.leds.forEach(led => {
      if (led.material) {
        led.material.color.setHex(cfg.color);
        led.material.emissive.setHex(cfg.emissive);
        led.material.emissiveIntensity = cfg.intensity;
        led.material.needsUpdate = true;
      }
    });

    // Update gripper light color
    if (this.gripperLight) {
      this.gripperLight.color.setHex(state === 'gripping' ? 0xff6600 : 0x00ffff);
      this.gripperLight.intensity = state === 'idle' ? 0.2 : 0.6;
    }
  }

  /**
   * Cosmetically animate the hydraulic piston (moves slightly with elbow angle).
   * @param {number} elbowAngle - current elbow rotation (radians)
   */
  updatePistons(elbowAngle) {
    this.pistons.forEach((piston, i) => {
      // Piston extends as elbow bends
      const ext = elbowAngle / (5 * Math.PI / 6);
      piston.scale.y = 0.9 + 0.2 * ext;
      piston.position.y = (piston.position.y || 0.7) + 0.001 * Math.sin(Date.now() * 0.003);
    });
  }

  /**
   * Pick/place interaction: close gripper near object to attach, open to release.
   * @param {number} gripperValue - normalized gripper openness 0 (closed) → 1 (open)
   * @param {string} gesture - current stable gesture label
   */
  updatePickAndPlace(gripperValue, gesture = 'NONE') {
    if (!this.pickObject || !this.endEffector) return;

    const state = this.pickState;
    const grip = Utils.clamp(gripperValue, 0, 1);
    const pickGesture =
      gesture === 'TWO_FINGERS' ||
      gesture === 'FOUR_FINGERS' ||
      (gesture === 'THREE_FINGERS' && !state.attached);

    const tryAttach =
      grip <= state.attachGripperThreshold ||
      pickGesture;
    const tryRelease =
      grip >= state.releaseGripperThreshold ||
      (gesture === 'THREE_FINGERS' && state.attached);

    if (!state.attached && tryAttach) {
      const { horizontalDist, verticalDist, directDist } = this._getGrabDistances();

      const nearForDirectPickup =
        (
          horizontalDist <= state.pickupHorizontalDistance &&
          verticalDist <= state.pickupVerticalDistance &&
          directDist <= state.pickupDistance
        ) || (
          horizontalDist <= state.pickupHorizontalDistance * 0.85 &&
          directDist <= state.pickupDistance * 1.10
        );

      if (nearForDirectPickup) {
        // Re-parent to end-effector while keeping world transform.
        this.endEffector.attach(this.pickObject);
        state.attached = true;
      }
    }

    if (state.attached && tryRelease) {
      // Move object back to world and drop it where the gripper currently is.
      this.scene.attach(this.pickObject);
      this.pickObject.getWorldPosition(this._tmpObjectPos);
      this.pickObject.position.set(
        this._tmpObjectPos.x,
        Math.max(this._tmpObjectPos.y, state.floorY + this.pickObjectHalfHeight),
        this._tmpObjectPos.z
      );
      state.attached = false;
    }

    // Keep released object above the floor and inside the platform radius.
    if (!state.attached) {
      this.pickObject.position.y = Math.max(this.pickObject.position.y, state.floorY + this.pickObjectHalfHeight);
      const r = Math.hypot(this.pickObject.position.x, this.pickObject.position.z);
      if (r > state.arenaRadius) {
        const scale = state.arenaRadius / r;
        this.pickObject.position.x *= scale;
        this.pickObject.position.z *= scale;
      }
      this.pickObject.rotation.y += 0.01;
    }
  }

  /** Compute gripper-to-object distances in world space. */
  _getGrabDistances() {
    this.endEffector.getWorldPosition(this._tmpEffectorPos);
    this._tmpGrabPos.copy(this._tmpEffectorPos);

    // Use finger midpoint when available; this is closer to the actual grab point.
    if (this.pivots.gripLeft && this.pivots.gripRight) {
      this.pivots.gripLeft.getWorldPosition(this._tmpGripLeftPos);
      this.pivots.gripRight.getWorldPosition(this._tmpGripRightPos);
      this._tmpGrabPos
        .copy(this._tmpGripLeftPos)
        .add(this._tmpGripRightPos)
        .multiplyScalar(0.5);
    }

    this.pickObject.getWorldPosition(this._tmpObjectPos);

    const dx = this._tmpGrabPos.x - this._tmpObjectPos.x;
    const dz = this._tmpGrabPos.z - this._tmpObjectPos.z;
    return {
      horizontalDist: Math.hypot(dx, dz),
      verticalDist: Math.abs(this._tmpGrabPos.y - this._tmpObjectPos.y),
      directDist: this._tmpGrabPos.distanceTo(this._tmpObjectPos)
    };
  }

  /**
   * Force-grab object with optional snap behavior.
   * When snap=false (default), attachment requires proximity and never teleports.
   */
  forceAttachObject(snap = false) {
    if (!this.pickObject || !this.endEffector) return false;
    if (this.pickState.attached) return true;

    if (!snap) {
      const d = this._getGrabDistances();
      const canAttach =
        d.horizontalDist <= this.pickState.pickupHorizontalDistance * 1.50 &&
        d.verticalDist <= this.pickState.pickupVerticalDistance * 1.30 &&
        d.directDist <= this.pickState.pickupDistance * 1.50;
      if (!canAttach) return false;
    }

    this.endEffector.attach(this.pickObject);
    if (snap) {
      this.pickObject.position.set(0, 0.36, 0.03);
    }
    this.pickState.attached = true;
    return true;
  }

  /** Force-release object at current gripper world position (manual fallback). */
  forceReleaseObject() {
    if (!this.pickObject || !this.endEffector) return false;
    if (!this.pickState.attached) return true;

    this.scene.attach(this.pickObject);
    this.pickObject.getWorldPosition(this._tmpObjectPos);
    this.pickObject.position.set(
      this._tmpObjectPos.x,
      Math.max(this._tmpObjectPos.y, this.pickState.floorY + this.pickObjectHalfHeight),
      this._tmpObjectPos.z
    );
    this.pickState.attached = false;
    return true;
  }

  /** Place object at a world XZ target on the floor plane. */
  placeObjectAt(x, z) {
    if (!this.pickObject) return false;
    if (this.pickState.attached) this.forceReleaseObject();

    this.pickObject.position.set(x, this.pickState.floorY + this.pickObjectHalfHeight, z);
    const r = Math.hypot(this.pickObject.position.x, this.pickObject.position.z);
    if (r > this.pickState.arenaRadius) {
      const scale = this.pickState.arenaRadius / r;
      this.pickObject.position.x *= scale;
      this.pickObject.position.z *= scale;
    }
    return true;
  }

  /** Reset object to initial spawn location and detach if needed. */
  resetObject() {
    if (!this.pickObject) return false;
    if (this.pickState.attached) this.forceReleaseObject();
    this.pickObject.position.copy(this.pickSpawn);
    this.pickObject.rotation.set(0, 0, 0);
    return true;
  }

  /** Distance diagnostics to help tune pickup reliability. */
  getGrabDebugInfo() {
    if (!this.pickObject || !this.endEffector) {
      return { attached: false, horizontal: null, vertical: null, direct: null };
    }
    const d = this._getGrabDistances();
    return {
      attached: this.pickState.attached,
      horizontal: Number(d.horizontalDist.toFixed(3)),
      vertical: Number(d.verticalDist.toFixed(3)),
      direct: Number(d.directDist.toFixed(3))
    };
  }

  // ─── Accessors ───────────────────────────────────────────────────────────

  getPivots()   { return this.pivots; }
  getLimits()   { return this.limits; }
  getArmRoot()  { return this.armRoot; }
  getPickObject() { return this.pickObject; }
  getFloorY() { return this.pickState.floorY; }
  isObjectAttached() { return this.pickState.attached; }
}
