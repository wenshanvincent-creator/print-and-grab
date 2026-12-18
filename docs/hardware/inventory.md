# Hardware inventory — 你说得队

Source: assets.hackflows.cn → 我的申请 (snapshot 2026-12-18). Team quota shown as "设备额度 4/2 台".
**Update the Status column whenever something is picked up, returned, or breaks.**

Status legend: `in hand` (已领未还) · `to pick up` (待领取) · `pending` (待审批 — not guaranteed!) · `returned`

## Main devices

| Device | Key specs | Status | What it's good at | Code folder |
|---|---|---|---|---|
| **RDK X5 开发套件** (地瓜机器人 D-Robotics) | 8×A55, **10 TOPS BPU**, MIPI camera ×2 (stereo), 40-pin GPIO, ROS 2 (TogetheROS) | **in hand** | Real-time vision on the edge, robot control, GPIO to sensors/servos | `edge/rdk-x5/` |
| **松果 CAM 大模型 AI 硬件开发套件** (OpenBMB PineaCam) | Axera **AX630C** NPU, 32 GB eMMC, 8 MP camera, 2.4" touchscreen, Wi-Fi 6 | to pick up | Self-contained smart camera; on-device small VLM (MiniCPM-V family) with a screen | `edge/pineacam/` |
| **华硕 Ascent GX10 AI 超级计算机** | NVIDIA **GB10** Grace Blackwell, **128 GB unified memory**, 4 TB SSD, DGX OS, ConnectX-7 | to pick up | Local "brain": run 70B–200B LLM/VLM, ASR/TTS, fine-tuning; no cloud needed | `server/gx10/` |
| **华硕 ProArt GR1X AI 迷你主机** | RTX Spark N1X, 128 GB, 4 TB SSD, Win11 Pro | **pending** | Windows box / second inference node. **Don't depend on it.** | — |
| **STACK ANYWAY 开发套件** (观点跃迁 45-in-1 Kit) | 45 modules: joystick, temp/humidity, ultrasonic, gyro, relay… (boxed) | to pick up — **partly must be returned** | Sensors + actuators + MCUs to give the AI a body | `firmware/esp32/` |

> ⚠️ The 45-in-1 kit is a **subset** of the 184-module online catalog in
> [stack-anyway-modules.csv](stack-anyway-modules.csv). When we pick it up, **write the exact
> 45 modules below** — until then, treat any catalog module as "maybe".

## Venue hardware lab (Zone C) — borrowable

With a participant badge you can borrow **MCU dev boards, multimodal sensors, servo modules**,
soldering tools and multimeters. Everything goes back on 12/20. Log what you borrowed here:

| Item | Qty | Borrowed by | Returned? |
|---|---|---|---|
| | | | |

## STACK ANYWAY kit — actual contents (fill in at pickup)

| # | Module | Qty | Must return? | Tested? |
|---|---|---|---|---|
| 1 | | | | |

## Catalog highlights (what *might* be in the kit)

From the 184-module catalog (16 categories). Most relevant for AI + hardware:

- **MCUs:** ESP32-DevKitC, ESP32-S3-N16R8, XIAO ESP32-S3, M5Stack StickS3, DFRobot UNIHIKER K10, ESP32 boards with built-in screens (2.4"–5")
- **Senses:** OV7670 camera, INMP441 / MAX9814 mics, MPU6050 IMU, VL53L0X laser ToF, HC-SR04 ultrasonic, HC-SR501 PIR, MAX30102 heart-rate/SpO₂, GY-906 IR thermometer, TCS34725 color, MQ-2/3/7/135 gas, BME280/680, soil moisture, water level, HX711 load cell, FSR402 pressure, PN532/RC522 NFC
- **Act:** SG90/MG90S/MG996 servos (180° and 360°), 28BYJ-48 stepper, DC motors, PCA9685 16-ch servo driver, TB6612/DRV8833/L298N motor drivers, relay, WS2812 LEDs (4–64), MAX7219 matrix, laser, MAX98357 I2S amp + 3 W speaker, buzzers
- **Show:** OLED 0.91–2.42", TFT 0.96–2.0", LCD1602
- **Talk:** HC-05/JDY-31 Bluetooth, NRF24L01, HC-12 433 MHz, IR TX/RX, ENC28J60 Ethernet; ESP32 has Wi-Fi/BLE built in
- **Power:** 18650/LiPo cells, TP4056 chargers, buck/boost converters

## Laptops / other team gear

| Owner | Machine | Notes |
|---|---|---|
| | MacBook Pro (Apple Silicon) | dev box; brew, gh, node, uv, arduino-cli |
| | | |
