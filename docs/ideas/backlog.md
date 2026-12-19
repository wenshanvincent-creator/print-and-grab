# Idea backlog

Scored with the [official-weight rubric](README.md#scoring-rubric--mirrors-the-official-hardware-track-judging):
Originality ×6 · Moves ×6 · Buildable ×5 · Crowd ×3 → /100.
Status: `seed` → `proposal` → `spiking` → `chosen` / `dropped`.

**Team direction (2026-12-18):** serious products, not playful/meme builds.

## Active

| # | Idea | Style | Hardware | Orig | Moves | Build | Crowd | /100 | Status | Proposal |
|---|---|---|---|---|---|---|---|---|---|---|
| 12 | **PrintPost — 打印取件分拣站**：一台臂服务两台打印机，取件→认主→放进用户格子；多人拼板后自动拆分，取件时质检 | 实用 | Panthera arm, 松果 CAM ×1–2 (overhead), cloud LLM, MuJoCo | 4 | 5 | 4 | 5 | 89 | proposal | [print-farm-sorter.md](proposals/print-farm-sorter.md) |
| 11 | **Dental follow-light**: the arm holds a light that follows the patient's mouth (face landmarks + visual servo) | 实用 | Panthera arm, 松果 CAM ×1–2, light | 5 | 5 | 4 | 5 | 94 | on hold | [dental-follow-light.md](proposals/dental-follow-light.md) |
| 10 | **Show-me laser**: ask and a laser points at it (VLM grounding); point with the ring and it tells you what it is | 跨界 | laser, 2 servos, X5 + camera, GX10 VLM, ring | 4 | 5 | 4 | 5 | 89 | proposal | [show-me-laser.md](proposals/show-me-laser.md) |
| 8 | **Control ring — point and twist**: a ring that rotates 3D models and controls the real device you point at | 实用 | XIAO ESP32-S3, IMU, compass, servos, 松果 CAM, WS2812, relay | 4 | 5 | 4 | 4 | 86 | proposal | [control-ring.md](proposals/control-ring.md) |
| 9 | **First-person memory**: chest camera + local VLM + agent = searchable personal memory, offline | 跨界 | 松果 CAM, GX10, ring tap, MAX30102 | 4 | 1 | 3 | 3 | 54 | proposal | [first-person-memory.md](proposals/first-person-memory.md) |
| 2 | Hand-following desk lamp/camera | 实用 | X5, servos, WS2812, GX10 | 3 | 5 | 4 | 4 | 80 | seed | |
| 3 | Offline home safety sentinel (fall/smoke/gas → alarm) | 实用 | X5, PIR, MQ, speaker, GX10 | 2 | 3 | 4 | 2 | 56 | seed | |
| 1 | Electronics tutor: camera recognizes modules + checks wiring | 实用 | CAM, GX10, kit | 4 | 1 | 3 | 3 | 54 | seed | |
| 5 | Focus/fatigue coach wearable | 实用 | XIAO S3, MAX30102, IMU, WS2812 | 3 | 2 | 3 | 2 | 51 | seed | |
| 4 | Room memory you can ask questions (superseded by #9) | 实用 | ESP32 nodes, CAM, GX10 | 3 | 1 | 3 | 2 | 45 | seed | |

## Dropped

| # | Idea | Why |
|---|---|---|
| 6 | Mood creature / token pet | Playful; team prefers serious products |
| 7 | Desk bureaucrat stamp robot | Playful; needs an arm we don't have |
| — | Voice-commanded pick-and-place arm | **No arm in inventory**; servos only maybe (venue lab) |

_Scores are first guesses by an agent — humans, overwrite them._
