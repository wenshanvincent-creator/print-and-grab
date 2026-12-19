# Control ring — "point and twist"

**Owner:** _unassigned_ · **Status:** proposal · **Style:** 硬核实用派 (hardcore practical)
**Compare with:** [first-person-memory.md](first-person-memory.md)

## One sentence
Anyone can control the devices around them **without an app or a screen** because a ring
on their finger knows which way their hand is pointing and how it's turning, and sends that
to whichever device they point at.

## Demo script (30 seconds, on a table)
1. A judge puts on the ring. On a laptop, a 3D model turns exactly as their hand turns.
2. They point at the **camera pan-tilt** and twist: the real camera follows their hand (its live view is on screen).
3. They point at the **LED lamp** and twist: the brightness follows. Point at the **fan** and flick: it switches on.
4. A small live readout shows ring → device latency (target < 50 ms) and which device is selected.

## Build levels (ship each before starting the next)

| Level | What works | Why it matters | Cut-off |
|---|---|---|---|
| **L0** | Ring streams its orientation; a browser 3D model follows it | Proves fusion + wireless; makes a nice video | 12/18 night |
| **L1** | **Physical twin:** a 2-servo pan-tilt (holding the 松果 CAM) copies the ring | Covers the "physically moves" 30% | 12/19 noon |
| **L2** | **Point to select:** calibrate each device's direction once; the ring picks the one you point at by compass heading; twist/flick controls it | The original part, with no camera needed | 12/19 16:00 |
| L3 (stretch) | RDK X5 camera confirms *what* you point at (a marker on each device + hand keypoints) | Robust selection; uses the X5's NPU | only if L2 is solid |
| L4 (stretch) | Voice + point: "turn **that** up" — GX10 speech-to-text + LLM merges words with pointing | Brings in the GX10; multimodal interaction | only if time is left |

**Baseline submission at 12/19 17:30 = whatever level is solid.** L1 alone is already a valid hardware-track entry.

## Hardware

| Item | Inventory status | Role |
|---|---|---|
| XIAO ESP32-S3 (or the smallest ESP32-S3 we have) | catalog — maybe in kit; venue lab lends MCUs | Ring brain: reads the motion sensor, runs fusion, sends over Wi-Fi/BLE |
| ICM-20602 or MPU6050 / MPU6500 (6-axis motion sensor) | catalog — maybe | Hand orientation |
| GY-271 QMC5883L compass (or LSM303DLHC) | catalog — maybe | Fixes yaw drift; **needed for L2 pointing** |
| TTP223 touch pad | catalog — maybe | "Clutch": hold to control, release to ignore motion |
| 3.7 V LiPo 80–200 mAh + TP4056 charger | catalog — maybe | Ring power |
| 2× SG90/MG90S servo (+ PCA9685 optional) | catalog — maybe; **venue lab lends servos** | Pan-tilt physical twin |
| 松果 CAM | to pick up | Rides on the pan-tilt; its view proves the twin follows |
| WS2812 ring/strip + ESP32 | catalog — maybe | Controllable lamp |
| KY-019 relay + small fan, or a DC motor | catalog — maybe | Controllable on/off device |
| RDK X5 | **in hand** | L3: camera pointing confirmation; can also drive the servos |
| GX10 | to pick up | L4 only |

**Missing hardware (risk):** the whole ring depends on the kit or the venue lab having an ESP32-S3
board, a 6-axis motion sensor and a small LiPo. **Check this first.** Without a compass, L2 falls back
to "clutch + gesture to cycle devices" instead of pointing.

## Architecture
```
 RING (XIAO ESP32-S3)                         RECEIVERS
 IMU 200 Hz ─► Madgwick fusion ─► quaternion ─┬─► laptop: WebSocket ─► three.js 3D model    (L0)
 compass ────► yaw correction                 ├─► pan-tilt ESP32/X5 ─► 2 servos            (L1)
 touch pad ──► clutch / click                 ├─► selector: heading → nearest device       (L2)
          UDP over Wi-Fi (fallback: BLE)      │     └─► lamp ESP32 (WS2812) / relay (fan)
                                              └─► X5 camera + hand keypoints (L3), GX10 voice (L4)
```
- Ring sends `{quat, clutch, gesture}` at ~100 Hz as UDP broadcast on the venue 5 GHz Wi-Fi
  (the organizers ask to avoid 2.4 GHz hotspots; ESP32 is 2.4 GHz only, so **test the venue Wi-Fi early**,
  fallback: BLE to a laptop, or our own router).
- Pan-tilt mapping: quaternion → yaw/pitch, clamp to the servo range, low-pass filter to stop jitter.
- Point-select: at startup, point at each device and tap to save its heading; then select the device
  with the smallest angle to the current heading (with hysteresis so it doesn't flicker).
- Gestures: twist (roll angle) = continuous value; quick flick (gyro spike) = toggle.

## Riskiest assumptions + spike plan
| # | Assumption | 1-hour test | Result |
|---|---|---|---|
| 1 | We have an ESP32-S3 + 6-axis sensor + LiPo | Open the kit / ask the venue lab | |
| 2 | Fusion is stable enough to drive servos without jitter | ESP32 + MPU6050 on a breadboard → print yaw/pitch/roll, wave it around | |
| 3 | ESP32 Wi-Fi works at the venue with low latency | Send UDP to a laptop, measure round-trip | |
| 4 | Servos run from our power without resetting the ESP32 | Separate 5 V supply for servos, shared ground | |

## Who does what (suggested)
- **Ring firmware:** IMU + fusion + UDP (`firmware/esp32/ring/`)
- **Receivers:** pan-tilt + lamp + relay firmware (`firmware/esp32/`)
- **Viewer + dashboard:** three.js page with latency readout (`server/gx10/` or `apps/viewer/`)
- **Physical build + video:** ring housing (tape/velcro band is fine), pan-tilt mount, demo recording

## Score (official weights)
| Originality ×6 | Moves ×6 | Buildable ×5 | Crowd ×3 | /100 |
|---|---|---|---|---|
| 4 | 5 | 4 | 4 | **86** |

Weakest spot: motion-sensing rings exist. The originality comes from **point-to-select across several
real devices**, so L2 matters for the score, not just L0/L1.
