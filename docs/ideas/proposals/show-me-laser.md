# Show-me laser — ask and it points, point and it tells

**Owner:** _unassigned_ · **Status:** proposal · **Style:** 虚实跨界派 / 硬核实用派 (hardware + VLM)
**Related:** [control-ring.md](control-ring.md) (the ring is the pointer in direction 2)

## One sentence
Anyone at a table can find things and learn what things are **without searching or typing**: ask
"where's the USB-C cable?" and a laser dot lands on it; aim the dot at something and ask "what is
this?" and it tells you. A vision-language model running locally on the GX10 connects words to places.

## Two directions, one rig

| | **Ask → it points** | **Point → it tells** |
|---|---|---|
| You do | Say or type what you want | Steer the laser dot with the control ring (fallback: KY-023 joystick), tap to ask |
| The VLM gets | Camera frame + your question | Camera frame + where the dot is |
| The VLM returns | A point in the image `{"x":…, "y":…, "label":…}` | A short description of the object under the dot |
| The rig does | Pan-tilt aims the laser at that point | Speaks / shows the answer |

The same calibration (image pixel ↔ servo angles) serves both directions, one each way.

## Demo script (30 seconds)
1. Cluttered table: cables, a servo, sensors, scissors, a cup.
2. Judge: *"Where's something to cut tape with?"* → dot lands on the scissors (on-screen: model output + time taken).
3. Judge puts on the ring, sweeps the dot onto a sensor, taps: *"HC-SR04 ultrasonic sensor: measures distance with sound pulses, about 2 cm to 4 m."*
4. Someone leans into the beam path → laser cuts out: *"Face detected: laser off."*

## Build levels

| Level | What works | Cut-off |
|---|---|---|
| **L0** | Pan-tilt + laser go to commanded angles; the camera finds the red dot in the frame | 12/18 night |
| **L1** | **Auto-calibration:** the rig sweeps ~16 angles, finds its own dot each time, fits pixel ↔ angle. Click anywhere on the screen → the dot goes there | 12/19 10:00 |
| **L2** | **Ask → it points** with typed questions + safety cutoff. *Minimum showcase* | 12/19 14:00 |
| **L3** | **Point → it tells**: ring (or joystick) steers the dot, tap → VLM describes | 12/19 16:30 |
| L4 (stretch) | Voice in (speech-to-text on the GX10) and spoken answers | if time is left |

Safety is not a stretch goal: **no public demo with the laser until the face cutoff works.** Otherwise swap
the laser for a focused LED spotlight or a servo-driven pointer stick.

## Hardware

| Item | Inventory status | Role |
|---|---|---|
| XC4490 laser module | catalog — maybe | The pointer (lowest power available) |
| 2× MG90S / MG996 servo (+ PCA9685) | catalog — maybe; **venue lab lends servos** | Pan-tilt |
| Camera fixed right next to the laser: X5 MIPI camera or 松果 CAM | X5 camera unconfirmed; 松果 CAM to pick up | Sees the table and the dot |
| RDK X5 | **in hand** | Drives servos, finds the dot, runs face detection for the cutoff |
| Ascent GX10 | to pick up | VLM (pointing + describing), speech-to-text |
| Control ring (XIAO ESP32-S3 + IMU + touch) or KY-023 joystick | maybe | Steering the dot in direction 2 |
| Laptop screen, USB mic, speaker | team-owned | Overlay with model output, voice |

**Missing hardware (risk):** the laser module and servos are only "maybe" (venue lab for servos). The
camera must sit close to the laser, or aiming errors grow with object height (parallax).

## Architecture
```
 question ─► GX10: VLM (pointing) ──► (x, y) in image ─► calib: pixel → pan/tilt ─► X5 ─► servos ─► laser dot
 ring/joystick ─► X5 ─► servos ─► dot position ─► calib: pan/tilt → pixel ─► GX10: VLM (describe region) ─► answer
 X5 camera ─► red-dot detector (calibration + checking) ; face detector ─► laser OFF
```
- **VLMs that can answer with a location:** e.g. Qwen2.5-VL, Molmo, or MiniCPM-V (OpenBMB, event sponsor), or newer versions. Prompt for JSON points; validate they fall inside the frame.
- **Calibration:** the table is roughly flat, so a homography or a 2D polynomial from ~16 auto-detected dots is enough. Refit in 10 s if the rig is bumped.
- **Closed loop (nice to have):** after aiming, detect the dot and nudge it toward the target pixel.
- **Accuracy budget:** 1° of servo error ≈ 17 mm at 1 m, so objects ≥ 3 cm across are fine.

## Riskiest assumptions + spike plan
| # | Assumption | 1-hour test | Result |
|---|---|---|---|
| 1 | We can get a laser (or LED) + 2 servos | Kit / venue lab | |
| 2 | A VLM on the GX10 points accurately on a cluttered table | 20 photos of our table, 20 questions, count hits; time each call (target < 3 s) | |
| 3 | We can find the red dot in camera frames reliably | Threshold red/brightness in HSV on the X5; test under venue lighting | |
| 4 | Pixel → angle calibration holds to ~2 cm | Auto-calibrate, then click 10 points and measure misses | |

## Who does what (suggested)
- **Rig:** pan-tilt, laser, safety cutoff, dot detection (`edge/rdk-x5/`)
- **Models:** VLM serving, pointing + describe prompts, speech (`server/gx10/`)
- **Calibration + glue:** pixel ↔ angle, closed loop, API between X5 and GX10
- **UI + demo:** screen overlay with model output and timing, demo table, video

## Score (official weights)
| Originality ×6 | Moves ×6 | Buildable ×5 | Crowd ×3 | /100 |
|---|---|---|---|---|
| 4 | 5 | 4 | 5 | **89** |

Weak spot: the hardware is simple, so the originality has to come from **language ↔ physical place in
both directions**. Make both directions work, or at least show the auto-calibration and live model output.
