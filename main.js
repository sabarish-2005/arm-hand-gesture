/**
 * main.js — Application Entry Point & Orchestration Layer
 *
 * Initializes all subsystems and runs the dual-loop architecture:
 *
 *   ┌─ MediaPipe Frame Loop (driven by camera frame rate ~30fps)
 *   │   CameraManager → GestureDetector → RobotArmController.handleGesture()
 *   │
 *   └─ Render Loop (requestAnimationFrame, ~60fps)
 *       RobotArmController.update() → Three.js render
 *
 * The two loops are intentionally decoupled:
 *   – Gesture detection latency doesn't block smooth 3D rendering.
 *   – Joint interpolation happens every render frame for buttery motion.
 */

// ─── Global Application State ────────────────────────────────────────────────

const App = {
  camera:       null,   // CameraManager
  gesture:      null,   // GestureDetector
  armModel:     null,   // RobotArmModel (Three.js geometry)
  armController: null,  // RobotArmController (gesture→joints)

  // Three.js core
  renderer:     null,
  scene:        null,
  threeCamera:  null,
  clock:        null,

  // Lighting refs (for dynamic updates)
  lights:       {},

  // Performance
  fps:          Utils.createFPSCounter(),
  isRunning:    false,

  // Demo runtime state
  demo: {
    running: false,
    token: 0
  },

  // UI element references
  ui: {}
};

// ─── DOM Ready ────────────────────────────────────────────────────────────────

window.addEventListener('DOMContentLoaded', async () => {
  cacheUIElements();
  await boot();
});

// ─── UI Element Cache ─────────────────────────────────────────────────────────

function cacheUIElements() {
  const ids = [
    'video-input', 'landmark-canvas', 'robot-canvas',
    'gesture-name', 'gesture-icon', 'gesture-desc', 'gesture-badge',
    'fps-counter', 'status-dot', 'status-text',
    'ctrl-mode',
    'btn-toggle-manual', 'btn-grab', 'btn-release', 'btn-reset-object', 'btn-auto-demo',
    'joint-base', 'joint-shoulder', 'joint-elbow',
    'joint-wrist-p', 'joint-wrist-r', 'joint-gripper',
    'bar-base', 'bar-shoulder', 'bar-elbow',
    'bar-wrist-p', 'bar-wrist-r', 'bar-gripper',
    'cmd-log', 'hand-x-bar', 'hand-y-bar',
    'hand-x-val', 'hand-y-val', 'confidence-bar', 'confidence-val'
  ];
  ids.forEach(id => {
    const el = document.getElementById(id);
    if (el) App.ui[id.replace(/-/g, '_')] = el;
  });
}

// ─── Boot Sequence ────────────────────────────────────────────────────────────

async function boot() {
  setStatus('Initializing…', 'loading');

  try {
    // 1. Three.js scene
    initThreeJS();
    setStatus('3D Engine Ready', 'ok');

    // 2. Build robot arm geometry
    App.armModel = new RobotArmModel(App.scene);
    App.armModel.build();

    // 3. Controller
    App.armController = new RobotArmController(
      App.armModel.getPivots(),
      App.armModel.getLimits(),
      App.armModel
    );
    App.armController.onStateChange = (entry) => appendCommandLog(entry);

    // 4. Camera manager
    App.camera = new CameraManager(
      App.ui.video_input,
      App.ui.landmark_canvas
    );
    await App.camera.initialize();
    setStatus('Camera Ready', 'ok');

    // 5. Gesture detector
    App.gesture = new GestureDetector(
      App.ui.video_input,
      App.ui.landmark_canvas,
      (result) => {
        App.armController.handleGesture(result);
        updateGestureUI(result);
      }
    );
    await App.gesture.initialize();
    setStatus('MediaPipe Ready', 'ok');

    // 6. Start MediaPipe camera loop
    App.camera.startMediaPipeLoop(
      (videoEl) => App.gesture.processFrame(videoEl)
    );

    // 7. Start render loop
    App.isRunning = true;
    App.clock = new THREE.Clock();
    requestAnimationFrame(renderLoop);

    // 8. Keyboard fallback controls
    attachKeyboardFallbackControls();
    attachButtonFallbackControls();
    attachSceneClickControls();
    setControlModeUI(false);

    setStatus('ONLINE — Gesture Control Active', 'active');

  } catch (err) {
    console.error('[Boot] Fatal error:', err);
    setStatus('ERROR: ' + err.message, 'error');
  }
}

// ─── Three.js Initialization ─────────────────────────────────────────────────

function initThreeJS() {
  const canvas = App.ui.robot_canvas;

  // ── Renderer ───────────────────────────────────────────────────────────────
  App.renderer = new THREE.WebGLRenderer({
    canvas,
    antialias:      true,
    alpha:          false,
    powerPreference: 'high-performance'
  });
  App.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  App.renderer.setSize(canvas.clientWidth, canvas.clientHeight);
  App.renderer.shadowMap.enabled  = true;
  App.renderer.shadowMap.type     = THREE.PCFSoftShadowMap;
  App.renderer.outputEncoding     = THREE.sRGBEncoding;
  App.renderer.toneMapping        = THREE.ACESFilmicToneMapping;
  App.renderer.toneMappingExposure = 1.1;

  // ── Scene ──────────────────────────────────────────────────────────────────
  App.scene = new THREE.Scene();
  App.scene.background = new THREE.Color(0x050810);
  App.scene.fog = new THREE.FogExp2(0x050810, 0.06);

  // ── Camera ─────────────────────────────────────────────────────────────────
  const aspect = canvas.clientWidth / canvas.clientHeight;
  App.threeCamera = new THREE.PerspectiveCamera(45, aspect, 0.05, 100);
  App.threeCamera.position.set(5.5, 4.5, 6.5);
  App.threeCamera.lookAt(0, 2.2, 0);

  // ── Lighting rig ───────────────────────────────────────────────────────────
  buildLighting();

  // ── Resize handler ────────────────────────────────────────────────────────
  window.addEventListener('resize', onWindowResize);

  // ── Optional: mouse orbit (simple arc-ball) ───────────────────────────────
  attachMouseOrbit();

  console.info('[Three.js] Scene initialized.');
}

function buildLighting() {
  // Ambient — very dark blue fill (simulates industrial workshop)
  const ambient = new THREE.AmbientLight(0x112244, 0.6);
  App.scene.add(ambient);

  // Key light — warm white from top-front-right
  const key = new THREE.DirectionalLight(0xfff0e0, 0.9);
  key.position.set(6, 10, 6);
  key.castShadow = true;
  key.shadow.mapSize.width  = 2048;
  key.shadow.mapSize.height = 2048;
  key.shadow.camera.near    = 0.5;
  key.shadow.camera.far     = 30;
  key.shadow.camera.left    = -6;
  key.shadow.camera.right   = 6;
  key.shadow.camera.top     = 10;
  key.shadow.camera.bottom  = -2;
  key.shadow.bias           = -0.001;
  App.scene.add(key);
  App.lights.key = key;

  // Fill light — cool cyan from top-left (simulates studio fill)
  const fill = new THREE.DirectionalLight(0x0088ff, 0.35);
  fill.position.set(-7, 6, 2);
  App.scene.add(fill);

  // Rim / back light — warm orange from behind (gives depth separation)
  const rim = new THREE.DirectionalLight(0xff4400, 0.20);
  rim.position.set(0, 3, -8);
  App.scene.add(rim);

  // Ground bounce — very soft upward fill (industrial floor reflection)
  const bounce = new THREE.HemisphereLight(0x334466, 0x1a0a00, 0.4);
  App.scene.add(bounce);

  // Dynamic point light at arm tip (updated each frame by controller)
  const tipLight = new THREE.PointLight(0x00e5ff, 0.5, 3.5);
  tipLight.position.set(0, 4, 0);
  App.scene.add(tipLight);
  App.lights.tip = tipLight;

  // Accent floor light (uplight from platform)
  const floor = new THREE.PointLight(0x0033aa, 0.3, 5);
  floor.position.set(0, 0.1, 0);
  App.scene.add(floor);
}

// ─── Render Loop ──────────────────────────────────────────────────────────────

function renderLoop() {
  if (!App.isRunning) return;
  requestAnimationFrame(renderLoop);

  const delta = App.clock.getDelta();
  const elapsed = App.clock.getElapsedTime();

  // ── 1. Advance joint interpolation ────────────────────────────────────
  App.armController.update();

  // ── 2. Animate tip light position (follows wrist pivot approximately) ─
  animateTipLight(elapsed);

  // ── 3. Subtle camera drift (cinematic idle motion) ────────────────────
  animateCameraIdle(elapsed);

  // ── 4. Render the Three.js scene ─────────────────────────────────────
  App.renderer.render(App.scene, App.threeCamera);

  // ── 5. Update telemetry UI ────────────────────────────────────────────
  updateTelemetryUI();

  // ── 6. FPS counter ───────────────────────────────────────────────────
  const fps = App.fps.tick();
  if (App.ui.fps_counter) App.ui.fps_counter.textContent = fps + ' FPS';
}

// ─── Camera Animation ─────────────────────────────────────────────────────────

let _cameraOrbit = { theta: 0.85, phi: 0.52, r: 9.5, isDragging: false };

function animateCameraIdle(t) {
  if (_cameraOrbit.isDragging) return;
  // Subtle yaw oscillation when idle (±2°)
  const drift = Math.sin(t * 0.08) * 0.035;
  const th = _cameraOrbit.theta + drift;
  const ph = _cameraOrbit.phi;
  App.threeCamera.position.set(
    _cameraOrbit.r * Math.sin(th) * Math.cos(ph),
    _cameraOrbit.r * Math.sin(ph) + 1.5,
    _cameraOrbit.r * Math.cos(th) * Math.cos(ph)
  );
  App.threeCamera.lookAt(0, 2.0, 0);
}

function animateTipLight(t) {
  // Pulse intensity slightly
  if (App.lights.tip) {
    App.lights.tip.intensity = 0.35 + 0.15 * Math.sin(t * 3);
  }
}

// ─── Mouse Orbit ─────────────────────────────────────────────────────────────

function attachMouseOrbit() {
  const canvas = App.ui.robot_canvas;
  let lastX = 0, lastY = 0;

  canvas.addEventListener('mousedown', (e) => {
    _cameraOrbit.isDragging = true;
    lastX = e.clientX;
    lastY = e.clientY;
  });

  window.addEventListener('mouseup', () => {
    _cameraOrbit.isDragging = false;
  });

  window.addEventListener('mousemove', (e) => {
    if (!_cameraOrbit.isDragging) return;
    const dx = (e.clientX - lastX) * 0.007;
    const dy = (e.clientY - lastY) * 0.005;
    _cameraOrbit.theta -= dx;
    _cameraOrbit.phi = Utils.clamp(_cameraOrbit.phi - dy, 0.1, Math.PI / 2 - 0.05);
    lastX = e.clientX;
    lastY = e.clientY;
    const { theta: th, phi: ph, r } = _cameraOrbit;
    App.threeCamera.position.set(
      r * Math.sin(th) * Math.cos(ph),
      r * Math.sin(ph) + 1.5,
      r * Math.cos(th) * Math.cos(ph)
    );
    App.threeCamera.lookAt(0, 2.0, 0);
  });

  // Scroll to zoom
  canvas.addEventListener('wheel', (e) => {
    _cameraOrbit.r = Utils.clamp(_cameraOrbit.r + e.deltaY * 0.01, 4, 18);
  }, { passive: true });

  // Touch support
  let lastTouchDist = null;
  canvas.addEventListener('touchstart', (e) => {
    if (e.touches.length === 1) {
      _cameraOrbit.isDragging = true;
      lastX = e.touches[0].clientX;
      lastY = e.touches[0].clientY;
    }
  });
  canvas.addEventListener('touchend', () => {
    _cameraOrbit.isDragging = false;
    lastTouchDist = null;
  });
  canvas.addEventListener('touchmove', (e) => {
    e.preventDefault();
    if (e.touches.length === 1 && _cameraOrbit.isDragging) {
      const dx = (e.touches[0].clientX - lastX) * 0.008;
      const dy = (e.touches[0].clientY - lastY) * 0.006;
      _cameraOrbit.theta -= dx;
      _cameraOrbit.phi = Utils.clamp(_cameraOrbit.phi - dy, 0.1, Math.PI / 2 - 0.05);
      lastX = e.touches[0].clientX;
      lastY = e.touches[0].clientY;
      const { theta: th, phi: ph, r } = _cameraOrbit;
      App.threeCamera.position.set(
        r * Math.sin(th) * Math.cos(ph),
        r * Math.sin(ph) + 1.5,
        r * Math.cos(th) * Math.cos(ph)
      );
      App.threeCamera.lookAt(0, 2.0, 0);
    }
  }, { passive: false });
}

function attachKeyboardFallbackControls() {
  const STEP = {
    base: 0.05,
    shoulder: 0.05,
    elbow: 0.05,
    wristPitch: 0.05,
    wristRoll: 0.06,
    gripper: 0.05,
  };

  window.addEventListener('keydown', (e) => {
    if (!App.armController) return;

    const k = e.key.toLowerCase();

    // Toggle manual mode: M key
    if (k === 'm') {
      if (e.repeat) return;
      const enable = !App.armController.manualMode;
      App.armController.setManualMode(enable);
      setControlModeUI(enable);
      setStatus(enable ? 'MANUAL MODE — Keyboard Active' : 'GESTURE MODE — Camera Active', 'active');
      return;
    }

    // Force grab/release are available in both modes.
    if (k === 'g') {
      if (e.repeat) return;
      tryGrabWithAssist('GRAB');
      return;
    }
    if (k === 'r') {
      if (e.repeat) return;
      App.armController.forceRelease();
      setStatus('RELEASE — Object Dropped', 'ok');
      return;
    }

    // Joint nudges in manual mode.
    if (!App.armController.manualMode) return;

    const map = {
      a: () => App.armController.nudgeJoint('base', +STEP.base),
      d: () => App.armController.nudgeJoint('base', -STEP.base),
      w: () => App.armController.nudgeJoint('shoulder', +STEP.shoulder),
      s: () => App.armController.nudgeJoint('shoulder', -STEP.shoulder),
      q: () => App.armController.nudgeJoint('elbow', +STEP.elbow),
      e: () => App.armController.nudgeJoint('elbow', -STEP.elbow),
      i: () => App.armController.nudgeJoint('wristPitch', +STEP.wristPitch),
      k: () => App.armController.nudgeJoint('wristPitch', -STEP.wristPitch),
      j: () => App.armController.nudgeJoint('wristRoll', +STEP.wristRoll),
      l: () => App.armController.nudgeJoint('wristRoll', -STEP.wristRoll),
      o: () => App.armController.nudgeGripper(+STEP.gripper),
      p: () => App.armController.nudgeGripper(-STEP.gripper),
    };

    if (map[k]) {
      map[k]();
      e.preventDefault();
    }
  });
}

function attachButtonFallbackControls() {
  const btnMode = App.ui.btn_toggle_manual;
  const btnGrab = App.ui.btn_grab;
  const btnRelease = App.ui.btn_release;
  const btnReset = App.ui.btn_reset_object;
  const btnAutoDemo = App.ui.btn_auto_demo;

  if (btnMode) {
    btnMode.addEventListener('click', () => {
      const enable = !App.armController.manualMode;
      App.armController.setManualMode(enable);
      setControlModeUI(enable);
      setStatus(enable ? 'MANUAL MODE — Button Active' : 'GESTURE MODE — Camera Active', 'active');
    });
  }

  if (btnGrab) {
    btnGrab.addEventListener('click', () => {
      tryGrabWithAssist('GRAB');
    });
  }

  if (btnRelease) {
    btnRelease.addEventListener('click', () => {
      App.armController.forceRelease();
      setStatus('RELEASE — Object Dropped', 'ok');
    });
  }

  if (btnReset) {
    btnReset.addEventListener('click', () => {
      App.armModel.resetObject();
      setStatus('RESET — Object Spawned', 'ok');
    });
  }

  if (btnAutoDemo) {
    btnAutoDemo.addEventListener('click', async () => {
      if (App.demo.running) {
        cancelAutoDemo('AUTO DEMO — Stopped');
        return;
      }
      await runAutoPickPlaceDemo();
    });
  }
}

function attachSceneClickControls() {
  const canvas = App.ui.robot_canvas;
  if (!canvas || !App.armModel || !App.threeCamera) return;

  const raycaster = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const hitPoint = new THREE.Vector3();
  const floorPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -App.armModel.getFloorY());
  let downX = 0;
  let downY = 0;

  canvas.addEventListener('pointerdown', (e) => {
    downX = e.clientX;
    downY = e.clientY;
  });

  canvas.addEventListener('pointerup', (e) => {
    const dragDist = Math.hypot(e.clientX - downX, e.clientY - downY);
    if (dragDist > 6) return;

    const rect = canvas.getBoundingClientRect();
    pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointer, App.threeCamera);

    const obj = App.armModel.getPickObject();
    if (obj && !App.armModel.isObjectAttached()) {
      const hit = raycaster.intersectObjects([obj], true);
      if (hit.length) {
        tryGrabWithAssist('CLICK GRAB');
        return;
      }
    }

    if (App.armModel.isObjectAttached() && raycaster.ray.intersectPlane(floorPlane, hitPoint)) {
      App.armController.forceRelease();
      App.armModel.placeObjectAt(hitPoint.x, hitPoint.z);
      setStatus('PLACE — Clicked Floor', 'ok');
    }
  });
}

function setControlModeUI(isManual) {
  if (App.ui.ctrl_mode) {
    App.ui.ctrl_mode.textContent = isManual ? 'MANUAL' : 'GESTURE';
  }
  if (App.ui.btn_toggle_manual) {
    App.ui.btn_toggle_manual.textContent = isManual ? 'MODE: MANUAL' : 'MODE: GESTURE';
  }
}

function setAutoDemoButtonState(isRunning) {
  if (!App.ui.btn_auto_demo) return;
  App.ui.btn_auto_demo.textContent = isRunning ? 'STOP DEMO' : 'AUTO DEMO';
}

function waitMs(ms) {
  return new Promise(resolve => setTimeout(resolve, ms));
}

function getGrabDistanceText() {
  if (!App.armModel?.getGrabDebugInfo) return '';
  const d = App.armModel.getGrabDebugInfo();
  if (d.direct == null) return '';
  return ` (d:${d.direct}, h:${d.horizontal}, v:${d.vertical})`;
}

function tryGrabWithAssist(source = 'GRAB') {
  const ok = App.armController.forceGrab(false);
  if (ok) {
    setStatus(`${source} — Object Attached`, 'ok');
    return true;
  }

  const aligned = App.armController.alignForGrab && App.armController.alignForGrab();
  const dist = getGrabDistanceText();
  if (aligned) {
    setStatus(`${source} FAILED — Arm Auto-Aligned${dist}`, 'error');
  } else {
    setStatus(`${source} FAILED — Show Object Clearly${dist}`, 'error');
  }
  return false;
}

function applyTargetPose(pose) {
  const ctrl = App.armController;
  if (!ctrl) return;

  Object.keys(pose).forEach((joint) => {
    const val = pose[joint];
    if (typeof val !== 'number') return;
    if (joint === 'gripper') {
      ctrl.target.gripper = Utils.clamp(val, 0, 1);
      return;
    }
    if (!(joint in ctrl.target)) return;
    const lim = ctrl.limits[joint] || { min: -Math.PI, max: Math.PI };
    ctrl.target[joint] = Utils.clamp(val, lim.min, lim.max);
  });
}

function cancelAutoDemo(statusText = 'AUTO DEMO — Cancelled') {
  App.demo.token++;
  App.demo.running = false;
  setAutoDemoButtonState(false);
  setStatus(statusText, 'ok');
}

async function runAutoPickPlaceDemo() {
  if (!App.armController || !App.armModel) return;

  App.demo.running = true;
  const token = ++App.demo.token;
  setAutoDemoButtonState(true);

  App.armController.setManualMode(true);
  setControlModeUI(true);
  setStatus('AUTO DEMO — Running', 'loading');

  App.armModel.resetObject();
  applyTargetPose({ base: 0.85, shoulder: -0.85, elbow: 1.2, wristPitch: 0.35, wristRoll: 0, gripper: 0.95 });
  await waitMs(900);
  if (token !== App.demo.token) return;

  let grabbed = false;
  for (let i = 0; i < 8 && !grabbed; i++) {
    grabbed = App.armController.forceGrab(false);
    if (!grabbed) {
      if (App.armController.alignForGrab) App.armController.alignForGrab();
      applyTargetPose({ base: 0.90, shoulder: -1.05, elbow: 1.26, wristPitch: 0.45, gripper: 0.05 });
      await waitMs(180);
      if (token !== App.demo.token) return;
    }
  }

  // Demo-only fallback: if strict physical grab fails due pose mismatch,
  // use assisted snap so users always see end-to-end pick/place.
  if (!grabbed) {
    grabbed = App.armController.forceGrab(true);
  }

  if (!grabbed) {
    cancelAutoDemo('AUTO DEMO — Grab Failed');
    return;
  }

  setStatus('AUTO DEMO — Grabbed', 'ok');
  await waitMs(450);
  if (token !== App.demo.token) return;

  applyTargetPose({ shoulder: -0.35, elbow: 0.85, wristPitch: 0.15 });
  await waitMs(950);
  if (token !== App.demo.token) return;

  applyTargetPose({ base: -0.75, shoulder: -0.18, elbow: 0.55, wristPitch: -0.05 });
  await waitMs(1200);
  if (token !== App.demo.token) return;

  App.armController.forceRelease();
  App.armModel.placeObjectAt(-1.35, 1.05);
  setStatus('AUTO DEMO — Placed', 'ok');
  await waitMs(550);
  if (token !== App.demo.token) return;

  applyTargetPose({ base: 0, shoulder: -0.3, elbow: 0.7, wristPitch: 0, wristRoll: 0, gripper: 0.2 });
  App.demo.running = false;
  setAutoDemoButtonState(false);
  setStatus('AUTO DEMO — Completed', 'active');
}

// ─── Resize Handler ───────────────────────────────────────────────────────────

function onWindowResize() {
  const canvas = App.ui.robot_canvas;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  App.threeCamera.aspect = w / h;
  App.threeCamera.updateProjectionMatrix();
  App.renderer.setSize(w, h);
}

// ─── UI Updates ───────────────────────────────────────────────────────────────

function updateGestureUI(result) {
  const { gesture, confidence, handX, handY } = result;
  const meta = App.gesture.getMeta(gesture);
  const ui = App.ui;

  // Gesture badge
  if (ui.gesture_name)  ui.gesture_name.textContent  = meta.label;
  if (ui.gesture_icon)  ui.gesture_icon.textContent  = meta.icon;
  if (ui.gesture_desc)  ui.gesture_desc.textContent  = meta.desc;
  if (ui.gesture_badge) {
    ui.gesture_badge.style.borderColor = meta.color;
    ui.gesture_badge.style.boxShadow   = `0 0 12px ${meta.color}55`;
  }

  // Confidence bar
  if (ui.confidence_bar) ui.confidence_bar.style.width = (confidence * 100) + '%';
  if (ui.confidence_bar) ui.confidence_bar.style.backgroundColor = meta.color;
  if (ui.confidence_val) ui.confidence_val.textContent = (confidence * 100).toFixed(0) + '%';

  // Hand position bars
  if (ui.hand_x_bar) ui.hand_x_bar.style.width = (handX * 100).toFixed(1) + '%';
  if (ui.hand_y_bar) ui.hand_y_bar.style.width = ((1-handY) * 100).toFixed(1) + '%';
  if (ui.hand_x_val) ui.hand_x_val.textContent = handX.toFixed(2);
  if (ui.hand_y_val) ui.hand_y_val.textContent = handY.toFixed(2);
}

function updateTelemetryUI() {
  const tele = App.armController.getTelemetry();
  const ui = App.ui;

  const joints = [
    { key: 'base',       label: 'base',       bar: 'bar_base'      },
    { key: 'shoulder',   label: 'shoulder',   bar: 'bar_shoulder'  },
    { key: 'elbow',      label: 'elbow',      bar: 'bar_elbow'     },
    { key: 'wristPitch', label: 'wrist_p',    bar: 'bar_wrist_p'   },
    { key: 'wristRoll',  label: 'wrist_r',    bar: 'bar_wrist_r'   },
  ];

  joints.forEach(({ key, label, bar }) => {
    const jKey = `joint_${label}`;
    if (ui[jKey] && tele[key]) {
      ui[jKey].textContent = tele[key].deg + '°';
    }
    const barEl = ui[bar];
    if (barEl) {
      const norm = App.armController.getNormalizedAngle(key);
      barEl.style.width = (norm * 100).toFixed(1) + '%';
    }
  });

  if (ui.joint_gripper && tele.gripper) {
    ui.joint_gripper.textContent = tele.gripper.pct + '%';
  }
  if (ui.bar_gripper && tele.gripper) {
    ui.bar_gripper.style.width = tele.gripper.pct + '%';
  }
}

function appendCommandLog(entry) {
  const log = App.ui.cmd_log;
  if (!log) return;
  const meta = App.gesture ? App.gesture.getMeta(entry.gesture) : { color: '#fff', icon: '—' };
  const row = document.createElement('div');
  row.className = 'log-entry';
  row.innerHTML = `
    <span class="log-time">${entry.time}</span>
    <span class="log-icon">${meta.icon}</span>
    <span class="log-gesture" style="color:${meta.color}">${entry.gesture}</span>
    <span class="log-conf">${entry.confidence}</span>
  `;
  log.prepend(row);
  // Keep max 8 entries
  while (log.children.length > 8) log.removeChild(log.lastChild);
}

// ─── Status Helper ────────────────────────────────────────────────────────────

function setStatus(message, state = 'ok') {
  const colors = { ok: '#39ff14', error: '#ff2244', loading: '#ffcc00', active: '#00e5ff' };
  if (App.ui.status_text) App.ui.status_text.textContent = message;
  if (App.ui.status_dot)  App.ui.status_dot.style.backgroundColor = colors[state] || '#fff';
  if (state === 'active' && App.ui.status_dot) {
    App.ui.status_dot.style.animation = 'pulse 1.2s infinite';
  }
}
