# Freenove Hexapod V3 — 3D Emulator

A standalone, zero-dependency 3D WebGL2 simulator for the **Freenove Hexapod Robot Kit V3** that faithfully mirrors the patched Arduino firmware in `ArduinoLibraries/FNHR/src/FNHRBasic.cpp`.

## Features

- **Exact V3 Firmware Kinematics**: Port of `RobotShape` (`a=35, b=50, g=49, c=15.75, d=22.75, e=55, f=70` mm), 6 leg origins, joint angle limits, forward/inverse kinematics, and 50 Hz (`20 ms`) `FlexiTimer2` step interpolation.
- **Patched V3 Gait & Posture Logic**:
  - `35 mm` step lift, `60 mm` stride, `25 mm` default body lift (`+0..35 mm` adjustable).
  - Wider stance (`+14 mm` radial) with dynamic crab-reach strafing (`+14 mm`).
  - **Tripod (2-step)**, **Ripple (4-step)**, and **Wave (6-step)** gait switching.
  - `CenterLegs`, `TwistBody` (move & rotate), `ResetAndSleep`, `Boot`, `Calibrate`, `Install (90°)`, and single-leg jogging.
- **3D WebGL2 Viewport (Zero External Dependencies)**:
  - Interactive orbit/pan/zoom camera, camera presets (`Iso`, `Top`, `Side`, `Front`), robot-follow mode, ground-contact rings, and 3D foot trajectory trails.
  - Slow-motion (`0.25x`), pause, and single-tick (`20 ms`) stepping for inspecting gait geometry.
- **Virtual Freenove TCP Protocol Bridge (`server.py`)**:
  - Exposes the exact binary protocol (`FNHROrders.h`) on TCP port `65535` so `tools/live_stats.py` and `ProcessingApp` can connect directly to the 3D emulator.

## Quick Start

```powershell
python emulator/server.py
```

This starts the local HTTP server (`http://127.0.0.1:8080/`), opens the 3D emulator in your default browser, and starts the virtual TCP bridge on port `65535`.

### Connect `live_stats.py` to the 3D Emulator

In a second terminal:

```powershell
python tools/live_stats.py --host 127.0.0.1
```

### Controls

- **Orbit / Pan / Zoom**: Left-drag to orbit, Right-drag or Shift+Left-drag to pan, Scroll to zoom.
- **Drive**: `W A S D` / Arrow keys + `Q`/`E` to turn, or use the on-screen D-pad & analog joystick.
- **Gait**: `1` Tripod, `2` Ripple, `3` Wave.
- **Mode**: `Space` Wake/Sleep, `R` Reset & Sleep.

## Running Tests

```powershell
node --test emulator/tests/kinematics.test.mjs
python -m unittest emulator/tests/test_server.py
```
