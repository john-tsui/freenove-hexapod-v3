# Freenove Hexapod V3 — Upgrade Decisions & Roadmap

This document captures the hardware, sensor, power, and mechanical upgrade decisions for turning the **Freenove Hexapod Robot Kit V3 (`FNM0019B`)** into a closed-loop, step-climbing autonomous robot with PC-offloaded vision/compute.

---

## 1. Current Baseline (Already Implemented)
- **Firmware (`ArduinoLibraries/FNHR/`)**:
  - Patched ISR safety, buffer bounds, kinematics bugs, and `Test/Remote.ino` CSN pin (`RF24(9, 10)`).
  - Upgraded gait: `defaultBodyLift = 25 mm`, `legLift = 35 mm`, `crawlLength = 60 mm`, wider stance (`+14 mm` radial) with dynamic crab-reach strafing (`+14 mm`), consistent turn direction, `CenterLegs()`, double-click joystick sleep/reset, and **Wave gait toggle on `S3`** (`S1` ON + `S3` ON = 6-step Wave gait, `S3` OFF = 2-step Tripod gait).
  - **Wi-Fi Station + SoftAP mode**: Joins home Wi-Fi (`NERV`) while keeping `"Freenove Hexapod Robot"` AP as fallback.
  - **Live telemetry (`requestTelemetry = 12`)**: Streams battery voltage, `U3(L)` (`A12`) & `U4(R)` (`A11`) 5 V servo rail voltages with round-robin ISR ADC sampling, stall/sag detection (`1.5 s`), and automatic safe `SleepMode()` thermal protection (`~2.5 s` sustained sag), plus robot state/mode, body lift, and 6 leg Z heights to `tools/live_stats.py` and `tools/switch_pro_controller.py`.
- **3D Emulator (`emulator/`)**:
  - Standalone WebGL2 simulator with exact V3 kinematics, Tripod/Ripple/Wave gaits, virtual TCP bridge (`:65535`), solid 3D obstacle/step collision physics, virtual IMU/ToF/foot-switch sensors, and a **kinematically verified 6-phase 10 cm rear-back step-climb test** (zero planted-foot sliding, sequential Wave-style `L2`→`L5` middle-leg lifts, and active obstacle collision checks; rigid-body dynamics/friction/torque validation in MuJoCo is the next sim-to-real gate).

---

## 2. Architecture Decisions

### Compute Offloading (PC over Wi-Fi vs. Onboard Pi)
- **Decision**: Keep heavy compute (OpenCV, YOLO, SLAM, path planning) on the **PC over `NERV` Wi-Fi** rather than mounting a Raspberry Pi 4/5 on the robot.
- **Why**:
  - The V3 hexapod runs on **2× 18650 Li-ion cells (~15–25 Wh, per V3.2 schematic)** and **9 g / 12 g micro-servos** (~150–200 g safe centered payload).
  - A Raspberry Pi 4/5 draws 4–10 W, exceeds the comfortable payload budget once cooled/mounted, and risks brownouts/reboots during servo current spikes; an **ESP32-S3-CAM** draws ~1 W and weighs ~10 g.
  - The V3 USB-C port (`P4` / `CH340C`) is **USB Device only** (not USB Host), so USB peripherals cannot plug directly into the Mega 2560.

### Camera + ToF Head
- **Decision**: Pair a lightweight **Seeed XIAO ESP32S3 Sense** (or **Freenove ESP32-S3-WROOM CAM**) with a **ToF sensor (`VL53L1X` or `VL53L5CX`)** rather than a heavy RGB-D unit like the Sipeed MaixSense A075V (~124 g, no onboard Wi-Fi, ~2.25 W).
- **Why**: Both the ESP32-S3-CAM and ToF sensors are native **3.3 V** (no level shifter needed between them), weigh ~15 g combined, and stream live video + depth over `NERV` Wi-Fi to the PC.
- **Power & Anti-Backfeed**: Feed the ESP32-S3-CAM from a dedicated **mini 5 V 3 A DC-DC buck regulator** wired after the battery switch `S1` (`VDC`) so Wi-Fi TX spikes don't overheat the V3 board's `U5` (`AMS1117-5V` linear regulator). **Share `GND` only with `P3`** — never tie the external buck's 5 V output into `P3`'s `5V` pin (which would fight `U5` and the `Q1`/`Q2` `Si2305` USB-vs-battery switch).

### Unified `P3` Sensor Stack (Closed-Loop Autonomous Walking & Step Climbing)
Onboard walking sensors share **`P3` (Header 8×2)**'s **I2C bus (`SDA = 20`, `SCL = 21`)**, with 5 V-capable `ADS7830` ADCs on the **5 V side** and 3.3 V sensors behind **one 4-channel `BSS138` 3.3 V↔5 V logic level shifter** (required because `P3` has onboard 10 kΩ pull-ups `R20`/`R21` to 5 V):

```text
P3 (SDA=20, SCL=21, 5V) ──┬── 0x48: ADS7830 #1 (5V — 6× FSR foot pressure pads)
                          ├── 0x49: ADS7830 #2 (5V — 6× 4-wire femur servo angles, full 0–5V range)
                          └── [BSS138 5V↔3.3V] ──┬── 0x68: MPU6050  (3.3V IMU pitch & roll; or BNO085/86)
                                                 └── 0x29: VL53L5CX (optional on P3; preferred on ESP32-S3-CAM 3.3V I2C)
```

- **Why `ADS7830` belongs on the 5 V side (before `BSS138`)**:
  - 4-wire analog-feedback servos are powered from `U3`/`U4` (`5.0 V`), so their internal pot wipers can exceed `3.6 V` (`VDD + 0.3 V` abs max on a 3.3 V `ADS7830`). Running `ADS7830` at `5 V` (rated `2.7–5.5 V`) prevents ADC clipping/damage and gives full 0–5 V dynamic range.
  - Keeping both `ADS7830`s on the 5 V side lowers the 5 V pull-up resistance from ~5 kΩ to ~2.5 kΩ (keeping 400 kHz I2C rise time $t_r \approx 170\text{ ns} < 300\text{ ns}$) and avoids overloading the 3.3 V side with too many parallel pull-ups ($I_{OL} < 3\text{ mA}$).

- **Why both FSRs + 4-wire feedback servos**:
  - **FSRs (or budget microswitches + `PCF8574`)**: Instant, zero-backlash ground/ledge landing detection, weight-transfer handoff, and slip/edge-drop detection.
  - **4-wire feedback servos (on the 6 weight-bearing femurs)**: Exact live joint angles, mid-air snag/stumble reflex (`actualAngle ≠ targetAngle`), per-servo stall/jam protection, and teach-by-showing pose capture—with no extra wires running down the legs.
  - Both are analog voltage sensors, so they share identical `ADS7830` 8-channel I2C ADC hardware and leave `Serial3 (14/15)`, `D2`, `D3`, `A0`, and `A1` on `P3` completely free.
  - *Mega 2560 note*: Run I2C at `400 kHz` Fast Mode (~2–3 ms for IMU + both ADCs); poll `VL53L5CX` in `loop()` (not the 20 ms ISR) or attach it to the ESP32-S3-CAM to save Mega RAM.

---

## 3. Mechanical & Servo Upgrades (for 10 cm Step Climbing)
- **High-grip silicone / rubber foot caps** *(Purchased — **Champion Vacuum Connector Caps 5 mm, `CVC46`**)*: Prevents smooth acrylic foot tips from slipping off step lips or sliding on floors during pull-up.
- **Stronger femur servos**: Current V3 servos have metal gear teeth on plastic gear axles/cases. Upgrading the **6 weight-bearing femur servos** (`Servo2, 5, 8, 11, 14, 17`) to higher-torque metal-gear micro servos (e.g., **MG92B** ~3.5 kg·cm, **EMAX ES08MD II** ~2.4 kg·cm, or **4-wire feedback micro servos**) provides the pull-up margin for a 10 cm rear-back climb.
  - *Spline compatibility*: Stock Freenove V3 servos use the **EMAX `ES08` micro spline (~4.0 mm / 15T)**—so **`EMAX ES08MD II`** is a direct horn drop-in, whereas **`MG90S` / `MG92B` / MG90-style 4-wire servos** use a larger **~4.8–5.0 mm (20T) spline** and require adapting their included horns to the acrylic leg brackets.
  - *Note*: Digital 3-wire servos (`ES08MD II`) do **not** provide position feedback back to the Mega; only 4-wire analog-feedback or smart serial bus servos do.
  - *Physical fit check*: `MG92B` (`22.8 × 12.0 × 31.0 mm`, `13.8 g`) is **~8.5 mm deeper** than standard 9 g micro servos (`~22.5 mm`). Caliper-check the femur acrylic cutout (`Hardware/FNK0031_Freenove Hexapod Robot Kit V3_Acrylic.DWG`) before ordering 6× `MG92B`.
  - *Power rail limit*: The V3 board's two `TD1583` 5 V servo regulators (`U3`/`U4`) are rated at **3 A each** (`100 µH 3 A` inductors, `220 µF` output caps, shared across 9 servos per side). Three high-torque femurs stalling together on one side can exceed 3 A — add **1000 µF 10 V / 16 V low-ESR bulk capacitors** across `U3`/`U4` 5 V rails and use sequential Wave-style lifts during climbs.

---

## 4. Estimated Parts & Costs (AUD, inc. GST)

| Phase | Parts | Est. Cost (AUD) | Suppliers (AU) |
| :--- | :--- | :--- | :--- |
| **Phase 1 — Grip & Tilt** | Silicone foot caps + `MPU6050` IMU + `BSS138` level shifter + DuPont wires | ~\$15 – \$25 | Core Electronics / Jaycar (`XC4486`, `XC4472`) |
| **Phase 2 — Vision + ToF Head** | `Seeed XIAO ESP32S3 Sense` (~\$31) + `PiicoDev VL53L1X` (~\$21) or `VL53L5CX` (~\$35–\$45) + 5 V 3 A mini buck (~\$6) | ~\$60 – \$85 | Core Electronics / Little Bird |
| **Phase 3a — Budget Foot Landing** | 6× mini microswitches + `PCF8574` I2C GPIO expander | ~\$10 – \$18 | Jaycar / Core Electronics |
| **Phase 3b — Full Closed-Loop** | 6× FSR pads (~\$25–\$90) + 6× 4-wire femur servos (~\$90–\$150) + 2× `ADS7830` I2C ADCs (~\$16–\$24) | ~\$135 – \$265 | Core Electronics / AliExpress |
| **Optional — 360° 2D LiDAR** | `RPLIDAR C1` (~\$140) or `LD19` (~47 g) bridged over Wi-Fi via ESP32-S3 | ~\$150 – \$175 | Core Electronics / Little Bird |

---

## 5. Recommended Build Order
1. **Silicone foot tips + `MPU6050` IMU + `BSS138` on `P3`**: Immediately adds real pitch/roll telemetry to `live_stats.py` and chassis self-leveling.
2. **Foot-landing sensors** (start with cheap microswitches + `PCF8574`, or jump straight to FSRs / 4-wire femur servos + `ADS7830`): Enables reactive uneven-terrain walking and real-world testing of the **5-phase 10 cm climb**.
3. **ESP32-S3-CAM + `VL53L5CX` head**: Streams live video + 8×8 depth to your PC over `NERV` for autonomous navigation and step detection.
