# Combination matrix

> ⚠️ **OUTDATED (2026-12-19):** written when we expected RDK X5, GX10 and the STACK ANYWAY kit. None of these are in play now.
> Use [inventory.md](../hardware/inventory.md) and the stack in [README.md](README.md#the-stack-we-have-verified-2026-12-19-see-inventory) instead.

Each cell: what the **pair** unlocks that neither does alone. Add lines freely — this is a
brainstorm surface for humans and agents. Mark a line ★ if someone wants to pursue it.

## Device × device

| | 松果 CAM | RDK X5 | GX10 | ESP32 + kit |
|---|---|---|---|---|
| **松果 CAM** | — | Two viewpoints: CAM = UI + "what is it", X5 = "where is it / track it" | CAM sees & shows; GX10 reasons over long history (memory, search, explain) | CAM decides → ESP32 acts (servo points, relay switches, LED signals) |
| **RDK X5** | | — | Fast loop on X5 (detect/track at 30 fps) + slow loop on GX10 (plan, talk) = classic embodied-AI split | X5 runs ROS 2, ESP32s are wireless limbs/sensor nodes (micro-ROS or MQTT) |
| **GX10** | | | — | Sensor stream → LLM that explains/forecasts; LLM writes commands back to actuators |
| **ESP32 + kit** | | | | — |

## Capability × kit modules

| Capability | Modules that enable it | Pairs with |
|---|---|---|
| **Move something** | SG90/MG996 servos + PCA9685, 28BYJ-48 stepper, DC motor + TB6612 | X5 (pan-tilt tracking, arm), GX10 (LLM-driven actions) |
| **Hear & speak** | INMP441 mic, MAX98357 amp + 3 W speaker | GX10 runs Whisper + LLM + TTS → voice agent with a body |
| **Sense the body** | MAX30102 heart rate/SpO₂, GY-906 IR temp, MPU6050 IMU, FSR402 pressure | Health / posture / fall-detection with VLM confirmation |
| **Sense the air** | MQ-2/3/7/135, BME680, SGP40, flame | Lab / kitchen safety sentinel; LLM explains readings |
| **Sense distance/presence** | VL53L0X ToF, HC-SR04, HC-SR501 PIR | Wake the expensive camera/model only when someone is there |
| **Identify things** | PN532/RC522 NFC, TCS34725 color, OV7670 | Tag objects; ground the VLM with IDs |
| **Show state** | WS2812 strips/rings, MAX7219 matrix, OLED/TFT | Ambient feedback without a laptop |
| **Weigh/measure** | HX711 load cell, ADS1115 | Inventory/kitchen/pharmacy tracking |
| **Grow things** | Soil moisture, water level, light (BH1750), relay (pump) | Plant agent |

## Seed one-liners (expand or kill)

- X5 + stereo/ToF + servos: a desk lamp/camera that **follows your hands** and the GX10 narrates what you're building.
- 松果 CAM looks at a breadboard; GX10 + the 184-image STACK ANYWAY catalog **identifies modules and checks wiring** → "electronics tutor".
- PIR wakes X5 → X5 detects person → GX10 VLM decides if something's wrong (fall, smoke) → speaker + LED + phone alert. All offline.
- ESP32 sensor nodes around a room → GX10 builds a **"room memory"** you can ask: "when did the window open? where are my keys?"
- MAX30102 + IMU wearable (XIAO ESP32-S3) + CAM → **focus/fatigue coach** that dims WS2812 lights and talks you into a break.
- Load cell + CAM + NFC → shared fridge / lab-parts shelf that knows what was taken and by whom.
