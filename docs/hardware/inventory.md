# Hardware inventory — 你说得队

Source: assets.hackflows.cn → 我的申请 (snapshot 2026-12-18), corrected by hand-testing on 2026-12-19. Team quota shown as "设备额度 4/2 台".
**Update the Status column whenever something is picked up, returned, or breaks.**

Status legend: `in hand` (已领未还) · `to pick up` (待领取) · `pending` (待审批 — not guaranteed!) · `returned`

## Main devices

> **Verified 2026-12-19 evening, what we actually have:** Panthera arm ×1, 松果 CAM ×3, Mini Pi biped ×1 (bonus only), plus our laptops.
> **Nothing else.** RDK X5, GX10 and GR1X are not available. STACK ANYWAY arrived but we're not using it.
> There's no local model server: the "brain" is the Mac plus cloud LLM/VLM APIs, plus the small models that run on the PineaCAM itself.

| Device | Qty | Verified facts | Status | Code / notes |
|---|---|---|---|---|
| **Panthera-HT 机械臂** (HighTorque motors) | 1 | 6 joints + gripper (CAN IDs 1–7) on a Livelybot board (USB). Python SDK `hightorque_robot` (Py 3.10, macOS arm64). **All 7 joints mapped and moved.** Official max joint speed **1 rad/s (57.3°/s)**. Manual ranges: J1 ±180°, J2 0–200°, J3 0–230°, J4/J5 ±90°, J6 ±180°. Shoulder/elbow need high torque caps (2–3) and the elbow is very stiff. Repeatable to ~0.001 rad. Payload and reach not measured | **in hand**, working | `edge/panthera/` · [notes](devices/panthera-arm.md) |
| **松果 CAM** (OpenBMB PineaCam = Sipeed MaixCAM2, AX630C NPU, 2.4" touchscreen, Wi-Fi) | 3 | Ubuntu 22.04 + MaixPy, SSH as root. **Stills top out at 2560×1440 and look soft/blurry, so no fine-detail inspection.** On-device models run fast: YOLO11 pose ~53 fps, face mesh (478 pts) ~30 fps, plus hand landmarks, gestures, face emotion/recognition, OCR, object detection (YOLO11/26, YOLO-World), depth, small LLM (Qwen2.5-0.5B), small VLM (SmolVLM-256M), ASR (SenseVoice), TTS (MeloTTS). Mic/speaker not checked | **in hand ×3.** Unit 1 (`maixcam2-943c`, Wi-Fi `10.30.246.196`) fully set up and currently gripped by the arm. Units 2–3 not set up yet | `edge/pineacam/` · [notes](devices/pineacam.md) |
| **Mini Pi 双足机器人** (高擎 HighTorque) | 1 | Walks with its own gamepad. Never seen by the Mac | **in hand, bonus only**: computer control not confirmed | — |
| RDK X5 · ASUS GX10 · ASUS GR1X | — | — | ❌ **not available** | — |

> ⚪ **STACK ANYWAY 45-in-1 kit: arrived late on 2026-12-19; the team chose not to use it.** The module catalog stays in
> [stack-anyway-modules.csv](stack-anyway-modules.csv) for reference only.

### Proven building blocks (working code, 2026-12-19)
- Arm: read joints, move one joint safely (manual limits, stall detection), lock a pose, teach a pose by hand, step-by-step gripper web panel.
- CAM: grab stills to the Mac; stream body pose or mouth position to the Mac over UDP (~30–53 fps).
- **CAM → arm visual servo** (camera on the gripper; the arm keeps a tracked face centred, no calibration): works live with a ~0.5–1 s correction.

## Venue hardware lab (Zone C) — borrowable

Not planned (the team wants to stay with the hardware above). With a participant badge you can borrow **MCU dev boards, multimodal sensors, servo modules**,
soldering tools and multimeters. Everything goes back on 12/20. Log what you borrowed here:

| Item | Qty | Borrowed by | Returned? |
|---|---|---|---|
| | | | |

## Laptops / other team gear

| Owner | Machine | Notes |
|---|---|---|
| | MacBook Pro (Apple Silicon) | dev box; brew, gh, node, uv, arduino-cli |
| | | |
