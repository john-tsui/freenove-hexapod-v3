# Freenove Hexapod V3 — Upgrade Parts List (AUD)

Shopping list for the upgrades described in [UPGRADE_PLAN.md](./UPGRADE_PLAN.md), with links to Australian suppliers (**Core Electronics**, **Little Bird**, **Jaycar**, **Mantis FPV**, **Phaser FPV**, **Aussie Aero Works**), **Amazon.com.au**, and **AliExpress**.

> All prices are approximate in **AUD (inc. GST)** and subject to store stock and exchange rates.

---

## 1. Core Sensor Stack (Shares `P3` I2C Bus)

| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **4-ch `BSS138` Bi-Directional 3.3 V↔5 V Logic Level Shifter** | Protects 3.3 V I2C sensors from `P3`'s onboard 5 V I2C pull-ups | \$3 – \$7 | [Core Electronics](https://core-electronics.com.au/search/?q=BSS138+logic+level+converter) · [Jaycar (`XC4486`)](https://www.jaycar.com.au/search?text=XC4486) · [Amazon AU](https://www.amazon.com.au/s?k=BSS138+logic+level+shifter) |
| 1 | **`MPU6050` 6-Axis IMU** *(budget)* **or** **`BNO085`/`BNO086` 9-DOF IMU** *(pro, zero-drift)* | Body pitch & roll tilt sensing for self-leveling and 10 cm rear-back climb | \$8–\$15 *(MPU6050)*<br>\$50–\$67 *(BNO085/86)* | [Core Electronics (MPU6050)](https://core-electronics.com.au/search/?q=MPU6050) · [Core Electronics (BNO086)](https://core-electronics.com.au/search/?q=BNO086) · [Little Bird (BNO085)](https://littlebirdelectronics.com.au/search?q=BNO085) · [Amazon AU](https://www.amazon.com.au/s?k=GY-521+MPU6050) |
| 1 | **`VL53L5CX` 8×8 Multi-Zone ToF** *(best for step height)* **or** **`VL53L1X`** *(single-point)* | Measures distance to step riser and detects step height ahead | \$46–\$53 *(VL53L5CX)*<br>\$21 *(VL53L1X)* | [Core Electronics (VL53L5CX)](https://core-electronics.com.au/search/?q=VL53L5CX) · [Core Electronics (PiicoDev VL53L1X)](https://core-electronics.com.au/search/?q=PiicoDev+VL53L1X) · [AliExpress (VL53L5CX)](https://www.aliexpress.com/w/wholesale-VL53L5CX.html) |

---

## 2. Foot-Landing & Closed-Loop Joint Feedback

### Option A — Budget Foot-Landing (Microswitches)
| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **`PCF8574` I2C 8-Bit GPIO Expander** | Reads all 6 foot-tip switches over `P3` I2C | \$4 – \$9 | [Core Electronics](https://core-electronics.com.au/search/?q=PCF8574) · [Amazon AU](https://www.amazon.com.au/s?k=PCF8574+I2C+expander) · [AliExpress](https://www.aliexpress.com/w/wholesale-PCF8574-I2C.html) |
| 6 | **Miniature Microswitches / Tactile Switches** | Binary ON/OFF landing trigger at each foot tip | \$3 – \$12 *(for 6)* | [Jaycar](https://www.jaycar.com.au/search?text=micro+switch+miniature) · [Core Electronics](https://core-electronics.com.au/search/?q=mini+microswitch) |

### Option B — Full Closed-Loop (FSR Pads + 4-Wire Femur Servos)
| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1–2 | **`ADS7830` 8-Channel I2C ADC** *(wire on **5 V side** of `P3` before `BSS138`)* | Reads 6× FSRs (`0x48`) and/or 6× 4-wire 5 V femur servos (`0x49`) with full 0–5 V range | \$15 ea *(AU)*<br>\$4–\$6 ea *(AliExpress)* | [Little Bird (Adafruit ADS7830)](https://littlebirdelectronics.com.au/search?q=ADS7830) · [Core Electronics](https://core-electronics.com.au/search/?q=ADS7830) · [AliExpress](https://www.aliexpress.com/w/wholesale-ADS7830-I2C-ADC.html) |
| 6 | **Round FSR Thin-Film Pressure Sensors (`FSR400` / `RP-C7.6-LT`)** | Analog weight/load & slip detection per foot (pair with 6× 10 kΩ resistors) | \$20–\$30 *(AliExpress)*<br>\$35–\$60 *(Amazon AU)* | [Amazon AU](https://www.amazon.com.au/s?k=RP-C7.6-LT+force+sensitive+resistor) · [AliExpress](https://www.aliexpress.com/w/wholesale-RP-C7.6-LT-FSR.html) · [Core Electronics](https://core-electronics.com.au/search/?q=force+sensitive+resistor) |
| 6 | **4-Wire Analog-Feedback Micro Servos** *(femurs only)* | Live shaft angle feedback, mid-air stumble reflex, and per-servo stall protection *(check spline: MG90-style 20T horns need trimming/drilling to fit V3 acrylic brackets)* | \$15 – \$25 ea | [Amazon AU](https://www.amazon.com.au/s?k=analog+feedback+micro+servo+4+wire) · [AliExpress](https://www.aliexpress.com/w/wholesale-analog-feedback-micro-servo.html) · [Core Electronics](https://core-electronics.com.au/search/?q=analog+feedback+servo) |

---

## 3. Wireless Vision Head (PC-Offloaded Compute)

| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **Seeed Studio `XIAO ESP32S3 Sense`** *(or Freenove ESP32-S3-WROOM CAM)* | Streams live Wi-Fi camera video (and optional ToF depth) to your PC (~10 g, ~1 W) | \$30.60 – \$31.80 | [Core Electronics](https://core-electronics.com.au/search/?q=XIAO+ESP32S3+Sense) · [Little Bird](https://littlebirdelectronics.com.au/search?q=XIAO+ESP32S3+Sense) · [Amazon AU](https://www.amazon.com.au/s?k=XIAO+ESP32S3+Sense) |
| 1 | **Mini 5 V 3 A DC-DC Buck Regulator** *(share GND only with `P3` — no 5 V backfeed)* | Dedicated 5 V supply off `S1` (`VDC`) so Wi-Fi TX spikes don't overheat `U5` | \$6 – \$12 | [Core Electronics (DFRobot 5V 3A)](https://core-electronics.com.au/search/?q=DFRobot+DC-DC+Buck+5V+3A) · [Jaycar (`XC4514`)](https://www.jaycar.com.au/search?text=XC4514) · [Amazon AU](https://www.amazon.com.au/s?k=MP1584EN+5V+buck+converter) |
| 2 | **`1000 µF` 10 V / 16 V Low-ESR Electrolytic Capacitors** | Bulk decoupling across `U3`/`U4` 5 V servo rails to absorb climb current spikes | \$2 – \$5 *(for 2)* | [Jaycar](https://www.jaycar.com.au/search?text=1000uF+16V+low+ESR) · [Core Electronics](https://core-electronics.com.au/search?q=1000uF+capacitor) |

---

## 4. Mechanical & Servo Torque Upgrades (for 10 cm Step Climbing)

| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1 pack | **Silicone / Rubber End Caps (4 mm or 5 mm ID)** | High-grip foot tips so acrylic legs don't slip off step lips | \$3 – \$6 | [Amazon AU](https://www.amazon.com.au/s?k=4mm+silicone+rubber+end+caps) · [AliExpress](https://www.aliexpress.com/w/wholesale-4mm-silicone-rubber-end-caps.html) |
| 6 | **High-Torque Metal-Gear Micro Servos (femurs)** *(if not using 4-wire servos)* | **`EMAX ES08MD II`** (~2.4 kg·cm, **direct spline match** for V3 horns) or **`MG92B`** (~3.5 kg·cm, **different 20T spline** & 31 mm depth — requires adapting included horns & checking cutout) | \$20 – \$24 ea *(AU RC)*<br>\$12 – \$16 ea *(AliExpress)* | [Mantis FPV (ES08MD II)](https://mantisfpv.com.au/search?q=ES08MD) · [Phaser FPV (ES08MD II)](https://www.phaserfpv.com.au/search?q=ES08MD) · [Aussie Aero Works (MG92B)](https://aussieaeroworks.com.au/search?q=MG92B) · [Amazon AU](https://www.amazon.com.au/s?k=TowerPro+MG92B+servo) |
| 1 pack | **2.54 mm Female-to-Female DuPont Jumper Wires** + **M2/M2.5 Nylon Standoffs** | Clean wiring to `P3` and mounting the camera/ToF head | \$5 – \$10 | [Core Electronics](https://core-electronics.com.au/search/?q=jumper+wires+female+female) · [Jaycar](https://www.jaycar.com.au/search?text=jumper+leads+socket+to+socket) |

---

## 5. Optional — 360° 2D LiDAR (for PC-Offloaded Room Mapping / SLAM)

| Qty | Item | Purpose | Est. Price (AUD) | Links |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **Slamtec `RPLIDAR C1`** *(or **LDROBOT `LD19`** ~47 g)* | 360° 12 m 2D laser scanner bridged over Wi-Fi via ESP32-S3 to PC | \$140 *(RPLIDAR C1)*<br>\$130–\$223 *(LD19)* | [Core Electronics (RPLIDAR C1)](https://core-electronics.com.au/search/?q=RPLIDAR+C1) · [Little Bird (LD19)](https://littlebirdelectronics.com.au/search?q=LD19+lidar) · [AliExpress (LD19)](https://www.aliexpress.com/w/wholesale-LD19-lidar.html) |

---

## Recommended Starter Cart (~$65–$90 AUD)
If you want to start in one order from **Core Electronics** (plus silicone caps from Amazon AU/AliExpress):
1. **Seeed Studio XIAO ESP32S3 Sense** (~\$30.60)
2. **PiicoDev VL53L1X** (~\$20.75) *or* **SparkFun Qwiic Mini VL53L5CX** (~\$45.75)
3. **`MPU6050` IMU** (~\$8–\$15)
4. **4-ch `BSS138` Logic Level Shifter** (~\$2.95)
5. **DFRobot 5 V 3 A Buck Module** (~\$6.20)
6. **Adafruit `PCF8574` I2C Expander** (~\$8.95) + 6× mini microswitches
