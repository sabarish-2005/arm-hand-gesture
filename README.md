# AI Gesture Robotic Arm Simulator

A browser-based 3D robotic arm simulator controlled using hand gestures.

This project combines:
- Three.js for real-time 3D rendering
- MediaPipe Hands for gesture detection
- Custom controller logic for robotic arm motion, pickup, and placement

## Features

- 6-DOF robotic arm simulation with animated joints
- Real-time webcam hand tracking
- Gesture-based control modes
- Object pick-and-place interaction
- Dual-hand and body-style command support
- Manual fallback controls (buttons and keyboard)
- Responsive telemetry UI

## Gesture Controls

Primary gestures:
- `OPEN_PALM`: Position control
- `CLOSED_FIST`: Hold/freeze arm
- `TWO_FINGERS`: Grip/pick
- `THREE_FINGERS`: Smart pick/release
- `FOUR_FINGERS`: Strong grab assist
- `THUMB_UP`: Wrist roll toggle
- `POINTING`: Fine aim mode

Additional modes:
- `DUAL_HAND`: Secondary-hand finger joint mapping
- `BODY_GESTURE`: Right-hand movement + left-hand pick/place actions

## Project Structure

- `index.html` - Main app layout and UI
- `style.css` - Visual design and responsive styles
- `main.js` - App bootstrapping, render loop, UI updates
- `cameraManager.js` - Webcam capture and frame loop
- `gestureDetector.js` - MediaPipe hand processing and gesture classification
- `robotArmModel.js` - 3D arm geometry, materials, pick-place physics
- `robotArmController.js` - Gesture-to-joint control mapping
- `utils.js` - Shared helper functions

## Run Locally

1. Open the project folder.
2. Start a static server in the folder root.
3. Open the served URL in a browser.

Example command:

```bash
npx serve . -l 8080
```

Then open:

- `http://localhost:8080`

## Manual Fallback Controls

- Toggle mode button: switch Gesture/Manual control
- `GRAB`: attempt object pickup
- `RELEASE`: drop object
- `RESET BOX`: reset object position
- `AUTO DEMO`: run automatic pick-place sequence

Keyboard shortcuts (manual mode):
- `M` toggle manual mode
- `W/S` shoulder
- `Q/E` elbow
- `A/D` base
- `I/K` wrist pitch
- `J/L` wrist roll
- `O/P` gripper open/close
- `G` grab
- `R` release

## Browser Permissions

- Camera access is required for gesture tracking.
- Allow webcam permission when prompted.

## Deployment

This app is static and can be deployed on any static hosting service.
GitHub Pages works out of the box for this repository.

## Notes

- Best results: good lighting and clear hand visibility.
- Keep your hand inside the camera frame for stable gesture detection.
