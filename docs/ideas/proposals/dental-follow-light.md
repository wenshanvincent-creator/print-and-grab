# Dental follow-light (牙科跟随照明)

**Owner:** team · **Status:** chosen ([ADR 0002](../../decisions/0002-dental-follow-light.md))

## One sentence
A dentist never touches the light again: a PineaCAM watches the patient's mouth, and the Panthera arm keeps the light aimed at it as the head moves.

## Demo script (30 seconds, on a table)
1. A judge sits in the "patient chair" and opens their mouth. The light swings over and centres on the mouth.
2. The judge turns or tilts their head. The light follows smoothly, about 40 cm away, without touching them.
3. Mouth closes or the judge leaves: the light dims, or the arm parks. A second PineaCAM screen shows the tracking view.
   Optional: say "左边一点" to nudge the light, or "停" to freeze it.

## Hardware
| Item | Status in inventory | Role |
|---|---|---|
| Panthera arm | in hand, tested (joints 6, 7) | Holds and aims the light |
| 松果 CAM #1 | in hand, on Wi-Fi | Mouth tracking (face landmarks on device), patient-facing |
| 松果 CAM #2 | in hand | Status screen / second view (optional) |
| Light | phone torch or any small LED lamp | Taped or gripped in the gripper |
| Mac | in hand | Follow controller (Python), talks to the arm over USB and the CAM over UDP |

**Missing hardware (risk):** a proper light (a phone torch works as a stand-in).

## Architecture
CAM (YOLO11 face + FaceLandmarks, about 30–50 fps) → UDP JSON {mouth_x, mouth_y, open_ratio} → Mac controller
→ proportional visual servo: image error → small joint-1 (yaw) / joint-2–3 (pitch) steps → `hightorque_robot` → arm.
The camera is either mounted next to the light on the arm (eye-in-hand: keep the mouth centred) or fixed (then error = mouth − light-spot, harder).
**Start with eye-in-hand**: the camera and light point the same way, so "centre the mouth in the image" equals "aim the light at the mouth".

## Riskiest assumptions + spike plan
1. Joints 1–3 can do smooth small steps at about 0.5 rad/s without jerks. Test: map directions with 0.1 rad moves, then a slow sine.
2. Mouth landmarks stay stable at 40 cm in venue light. Test: stream from CAM and log the jitter.
3. The loop is stable (no oscillation) with about 30 ms latency. Test: dry-run the controller first (print commands), then low gains.

## Spike results (2026-12-19 afternoon)
- Mounting: PineaCAM gripped in the gripper with [gripper_ui.py](../../../edge/panthera/gripper_ui.py) (step-by-step web panel). The jaw tip may show as a blur in the top-right corner, about 5% of the frame; it doesn't matter.
- Working pose taught by hand and locked with [hold_pose.py](../../../edge/panthera/hold_pose.py) (`poses.json` → `work`). Low holding torques: the pose is stable.
- Mouth tracking on the CAM: about 30 fps, face found in 77–100% of frames at about 50 cm.
- Direction calibration (`follow.py --calibrate`): J5 +0.12 rad → mouth −71 px in x; J4 +0.12 rad → mouth +73 px in y, i.e. about 600 px/rad.
  Use `--yaw 5 --pitch 4 --yaw-sign 1 --pitch-sign -1`.
- **Live follow works** (`--deadband 0.02`, gain 2.0): the light centres the mouth, then follows head moves. Errors peaked at 0.11 of the frame and were corrected
  in about 0.5–1 s. J5 swept 0.42–0.56 and J4 −0.41 to −0.29. No faults, no runaway. Slight overshoot on fast moves; tune gain and latency next.

## Score (official weights)
Originality 5 · Moves 5 · Buildable 4 · Crowd 5 → **94**
