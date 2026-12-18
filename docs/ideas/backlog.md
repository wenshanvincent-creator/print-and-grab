# Idea backlog

Scored with the [official-weight rubric](README.md#scoring-rubric--mirrors-the-official-hardware-track-judging):
Originality ×6 · Moves ×6 · Buildable ×5 · Crowd ×3 → /100.
Status: `seed` → `proposal` → `spiking` → `chosen` / `dropped`. Style = 实用 / 整活 / 跨界 (the three hardware-track styles).

| # | Idea | Style | Hardware | Orig | Moves | Build | Crowd | /100 | Status |
|---|---|---|---|---|---|---|---|---|---|
| 2 | **Hand-following desk lamp/camera** — servo pan-tilt tracks your hands, AI narrates what you build | 实用 | X5, servos, PCA9685, WS2812, GX10 | 3 | 5 | 4 | 4 | 80 | seed |
| 6 | **Mood creature** — a little servo/LED "pet" that reads your face (CAM) + heart rate and acts out emotions; begs for TokenPay "snacks" when its token budget runs out | 整活+跨界 | CAM, servos, WS2812, MAX30102, speaker, GX10 | 5 | 4 | 3 | 5 | 84 | seed |
| 7 | **Desk bureaucrat** — a robot arm that only stamps your paper if an LLM approves your "application" spoken aloud; absurdly strict | 整活 | X5, servos ×3–4, mic, speaker, GX10 | 5 | 5 | 3 | 5 | 90 | seed |
| 3 | Offline home safety sentinel (fall/smoke/gas → alarm) | 实用 | X5, PIR, MQ, speaker, GX10 | 2 | 3 | 4 | 2 | 56 | seed |
| 1 | Electronics tutor: camera recognizes modules + checks wiring | 实用 | CAM, GX10, kit | 4 | 1 | 3 | 3 | 54 | seed |
| 4 | Room memory you can ask questions | 实用 | ESP32 nodes, CAM, GX10 | 3 | 1 | 3 | 2 | 45 | seed |
| 5 | Focus/fatigue coach wearable | 实用 | XIAO S3, MAX30102, IMU, WS2812 | 3 | 2 | 3 | 2 | 51 | seed |

_First-guess scores by an agent after reading the judging rules: things that physically move
and are fun outrank screen-only "smart" ideas. Humans: argue, re-score, add rows._

**TokenPay add-on:** any idea where the device "spends tokens" on cloud LLM calls (6, 7) can
enter the TokenPay track as well — but a main-track prize and a TokenPay prize don't stack.
