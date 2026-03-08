/**
 * cameraManager.js — Webcam & Video Stream Manager
 *
 * Responsibilities:
 *  - Request browser camera permission
 *  - Pipe the live video stream into the MediaPipe Camera utility
 *  - Expose a canvas that shows the mirrored video feed + landmark overlay
 *  - Emit status events (ready, error, frame)
 */

class CameraManager {
  /**
   * @param {HTMLVideoElement}  videoEl   – Hidden video element used as MediaPipe source
   * @param {HTMLCanvasElement} outputCanvas – Canvas shown to the user
   */
  constructor(videoEl, outputCanvas) {
    this.video        = videoEl;
    this.canvas       = outputCanvas;
    this.ctx          = outputCanvas.getContext('2d');
    this.mpCamera     = null;   // MediaPipe Camera instance
    this.isReady      = false;
    this.onFrameReady = null;   // Callback injected by GestureDetector

    // Target resolution
    this.width  = 640;
    this.height = 480;
  }

  // ─── Lifecycle ─────────────────────────────────────────────────────────────

  /**
   * Initialize the webcam and start the frame loop.
   * Returns a Promise that resolves once the first frame arrives,
   * or rejects if the user denies camera permission.
   */
  async initialize() {
    // Resize the output canvas to match desired resolution
    this.canvas.width  = this.width;
    this.canvas.height = this.height;

    try {
      // Request the highest-quality stream available
      const stream = await navigator.mediaDevices.getUserMedia({
        video: {
          width:       { ideal: this.width },
          height:      { ideal: this.height },
          frameRate:   { ideal: 60, min: 30 },
          facingMode:  'user'
        },
        audio: false
      });

      this.video.srcObject = stream;
      this.video.play();

      console.info('[CameraManager] Webcam stream acquired.');
      this.isReady = true;
      return stream;

    } catch (err) {
      console.error('[CameraManager] Camera access denied:', err);
      this._drawError('Camera access denied.\nPlease allow camera permissions.');
      throw err;
    }
  }

  /**
   * Start the MediaPipe Camera utility, which pulls frames from the video element
   * and feeds them into the provided async callback (the Hands model's .send()).
   *
   * @param {Function} sendToMediaPipe  – async (videoEl) => void
   */
  startMediaPipeLoop(sendToMediaPipe) {
    if (!window.Camera) {
      console.error('[CameraManager] MediaPipe Camera utility not loaded.');
      return;
    }

    this.mpCamera = new Camera(this.video, {
      onFrame: async () => {
        // Draw the live video frame onto our output canvas (mirrored)
        this._drawMirroredFrame();
        // Invoke MediaPipe Hands processing
        if (sendToMediaPipe) await sendToMediaPipe(this.video);
      },
      width:  this.width,
      height: this.height
    });

    this.mpCamera.start();
    console.info('[CameraManager] MediaPipe frame loop started.');
  }

  /** Stop the camera and release all resources */
  stop() {
    if (this.mpCamera) this.mpCamera.stop();
    if (this.video.srcObject) {
      this.video.srcObject.getTracks().forEach(t => t.stop());
    }
    this.isReady = false;
    console.info('[CameraManager] Camera stopped.');
  }

  // ─── Rendering Helpers ────────────────────────────────────────────────────

  /**
   * Draw the current video frame onto the canvas, mirrored horizontally.
   * Mirroring makes hand movements feel natural (like a mirror, not a window).
   */
  _drawMirroredFrame() {
    const { ctx, canvas, video } = this;
    ctx.save();
    // Flip horizontal: translate to right edge, scale X by -1
    ctx.translate(canvas.width, 0);
    ctx.scale(-1, 1);
    ctx.drawImage(video, 0, 0, canvas.width, canvas.height);
    ctx.restore();
  }

  /**
   * Overlay the raw video onto the canvas WITHOUT mirroring.
   * Used if MediaPipe is drawing results on an already-mirrored canvas.
   */
  drawFrame() {
    this.ctx.drawImage(this.video, 0, 0, this.canvas.width, this.canvas.height);
  }

  /** Render a fallback error message directly on the canvas */
  _drawError(message) {
    const { ctx, canvas } = this;
    ctx.fillStyle = '#0a0d1a';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = '#ff4455';
    ctx.font = 'bold 18px "Share Tech Mono", monospace';
    ctx.textAlign = 'center';
    const lines = message.split('\n');
    lines.forEach((line, i) =>
      ctx.fillText(line, canvas.width / 2, canvas.height / 2 + i * 28 - (lines.length - 1) * 14)
    );
  }

  /** Draw a "Waiting for camera…" placeholder */
  drawWaiting() {
    const { ctx, canvas } = this;
    ctx.fillStyle = '#050810';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    // Animated scanning line
    const time = Date.now() / 1000;
    const scanY = ((time % 2) / 2) * canvas.height;
    const grad = ctx.createLinearGradient(0, scanY - 40, 0, scanY + 40);
    grad.addColorStop(0, 'rgba(0,229,255,0)');
    grad.addColorStop(0.5, 'rgba(0,229,255,0.2)');
    grad.addColorStop(1, 'rgba(0,229,255,0)');
    ctx.fillStyle = grad;
    ctx.fillRect(0, scanY - 40, canvas.width, 80);

    ctx.fillStyle = '#00e5ff';
    ctx.font = '16px "Share Tech Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('INITIALIZING CAMERA...', canvas.width / 2, canvas.height / 2);
  }

  // ─── Accessors ────────────────────────────────────────────────────────────

  getContext() { return this.ctx; }
  getCanvas()  { return this.canvas; }
  getDimensions() { return { width: this.width, height: this.height }; }
}
