# Panthera arm (HighTorque motors + Livelybot Communication Board)

Bring-up: 2026-12-19, macOS (Apple Silicon), SDK wheel `hightorque_robot-1.0.0-cp310-cp310-macosx_12_0_arm64.whl`
(kept in `docs/source/`, which is gitignored; ask the team for it).

## Status
- ✅ SDK installs and imports (Python **3.10 only**, numpy < 2). C++ SDK 4.4.7, params SDK v4.6.0.
- ✅ Talks to the board: CANboard firmware **v4.8.8**.
- ✅ All **7 motors** answer: CAN IDs 1–7, motor firmware **v4.14.1**, no faults.
- ✅ Reading joint positions works.
- ✅ Motion works (gripper, ID 7): `pos_vel_MAXtqe(p0+0.1, 0.3, 0.5)` reached +0.098 rad at ~0.2 rad/s, settled in ~0.7 s,
  went back to 0.000, and `stop()` made it limp again (mode 10 = position control, 0 = idle). No faults. Test passed twice.
  Script: [edge/panthera/move_test.py](../../../edge/panthera/move_test.py) (`--id N` builds a config with only motor N, based on [gripper.yaml](../../../edge/panthera/gripper.yaml)).
- ✅ Joint 6 (wrist, ID 6): +0.1 rad from +0.057 → reached +0.1565 (moved +0.0993) in ~0.5 s, peak torque reading 0.31,
  went back to +0.0565 (error −0.0006), released to limp. No faults.
- ✅ Joint 6 speed (2026-12-19, [speed_test.py](../../../edge/panthera/speed_test.py), 0.4 rad back-and-forth moves):

  | tmax | vel set | peak speed | average speed | time to 90% |
  |---|---|---|---|---|
  | 0.5 | 0.5 / 1 / 2 / 4 | 0.9 / 1.8 / 3.5 / 4.7 rad/s | 0.5 / 1.0 / 1.8 / 2.2 | 0.75 / 0.38 / 0.20 / 0.16 s |
  | 1.0 | 4 / 6 / 8 | 7.0–7.4 rad/s (~420°/s) | 3.0–3.5 | 0.10–0.12 s |

  `vel` ≈ average speed; the peak is about 1.8× that. Above that, **the torque cap sets the speed limit** (peak torque reading sits at the cap).
  A 0.4 rad (23°) wrist move takes 0.1 s at tmax 1.0. Didn't push further. No faults; position came back to within 0.002 rad.
- ⬜ Joints 1–5 not moved yet.
- ⬜ Real motor model per joint unknown. Config uses `5046_20` as a placeholder. Torque values and gains may be scaled wrong until this is fixed.

## Joint map (Panthera-HT manual §2.1 + our tests)
The manual page photo is in `docs/source/panthera-manual-joints.jpg` (gitignored, ask the team).
Official max joint speed: **57.3°/s = 1 rad/s** (J1–J7). Our scripts cap commands at that and refuse targets outside the ranges below.

| ID | Part | Range (manual) | Rest pose reading | + direction (tested 2026-12-19) | Torque cap needed to move |
|---|---|---|---|---|---|
| 1 | Base yaw | −180°~180° | varies (−1.66 / −1.76) | **turns left** | 0.5 is enough |
| 2 | Shoulder | 0°~200° | 0.000 (at lower stop) | **upper arm lifts** | **2.0** (needs ~1.7 to break away, ~1.1 to hold at +16°) |
| 3 | Elbow | 0°~230° | 0.000 (at lower stop) | **forearm lifts** | **3.0** (very stiff; ~3 both ways) |
| 4 | Wrist pitch | −90°~90° | ~0.00 | **wrist lifts** | **2.0** (1.0 stalls at +0.04) |
| 5 | Wrist yaw | −90°~90° | ~0.09 | **wrist turns left** | **1.0** (holds with ~0.2) |
| 6 | Wrist roll | −180°~180° | varies | — | 0.5 |
| 7 | Gripper | — | varies | — | 0.5 |

⚠️ In the folded rest pose the wrist hangs down near the J1 base motor. Lowering J3 can jam the wrist against J1
(happened once: stuck at +0.10 and freed by hand). Lift J2 first, or keep J3 moves small near rest.
⚠️ Early on we ran J6 up to ~7 rad/s peak, **7× the official max**. There were no faults, but don't repeat that.

## Connection
- One USB cable goes to the **Livelybot Communication Board** (USB VID 51953 / PID 65535, serial `2024051701`).
  It shows up as 7 CDC ports: `/dev/cu.usbmodem2024051701{1,3,5,7,9,B,D}`. The SDK finds them itself; leave `Serial_Type: /dev/ttyACM` as it is, even on macOS.
- The motors are on whichever board CAN port the arm cable is plugged into: **`serial_id: 7`** at first, **`2`** after someone moved the cable (2026-12-19 afternoon).
  If every motor shows "disconnected" while the board itself answers, rescan all channels (see Gotchas). The scripts now refuse to move if a motor reads 999 (no response).
- The CP2102N (`/dev/cu.usbserial-*`) on the same hub is a different device, not the arm.

## Setup
```bash
uv venv -p 3.10 .venv
uv pip install -p .venv/bin/python docs/source/hightorque_robot-1.0.0-cp310-cp310-macosx_12_0_arm64.whl
.venv/bin/python -u edge/panthera/read_state.py --watch   # read-only; move joints by hand
```
Config: [edge/panthera/arm.yaml](../../../edge/panthera/arm.yaml).

## YAML schema (no docs ship with the wheel; worked out by testing the parser)
`robot:` → `robot_name`, `Serial_Type`, `Seial_baudrate` (*sic*, 4000000), `motor_timeout_ms` (0–32760),
`CANboard_num`, `CANboard:` → `<name>:` → `CANport_num`, `CANport:` → `<name>:` → `serial_id`, `motor_num`,
`motor:` → `<name>:` → `type` (string such as `"5046_20"`; a bare `"5046"` is rejected), `id`, `name`, `num`,
`pos_limit_enable`, `pos_upper`, `pos_lower`, `tor_limit_enable`, `tor_upper`, `tor_lower`.
Valid types: 3536_32, 4438_30, 4438_32, 4538_19, 5043_20, 5046_20, 5047_9, 5047_36, 5047_36_2, 6056_36, 7256_35, 60SG_35, 60BM_35, General.

## API (Python)
- `Robot(cfg)` → `get_motors()`, `get_motor_by_id/name`, `send_get_motor_state_cmd()`, `motor_send_cmd()`,
  `set_stop()`, `set_reset()`, `set_reset_zero()` (⚠ rewrites the zero point of **every** motor), `set_timeout(ms)`.
- `Motor`: `get_current_motor_state()` → `.position` (rad), `.velocity` (rad/s), `.torque` (N·m), `.mode`, `.fault`;
  commands `position`, `velocity`, `torque`, `pos_vel_MAXtqe(pos, vel, tmax)`, `pos_vel_kp_kd`, `pos_vel_tqe_kp_kd`, `stop`, `brake`.
  Commands are queued; `robot.motor_send_cmd()` sends them out.

## Gotchas
- In `pos_vel_MAXtqe(pos, vel, tmax)` the `vel` argument is **not a hard speed limit**: we asked for 0.3 rad/s and saw −0.59 rad/s on the way back on joint 6.
  For slow, safe motion, send a ramp of small position steps yourself.
- `get_current_motor_state()` returns a **live reference** that the next state read overwrites. Copy the floats out (`float(s.position)`) if you need to keep them.
- To test one motor, use a config that contains only that motor, so nothing else can be commanded by accident.
- The SDK starts background threads that keep Python running after the script ends: finish with `os._exit(0)`.
  That skips flushing stdout, so run with `python -u` (otherwise piped or redirected output is lost).
- Motors that are configured but missing only print a "disconnected" warning; init still goes ahead.
  To find channels and IDs, list every channel × IDs 1–8 in the config and check the version table.
- This macOS build has LCM publishing turned off.
