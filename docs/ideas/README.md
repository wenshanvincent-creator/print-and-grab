# How we get ideas: combine first, then find the story

We **don't** start from "what would be cool" and then discover we lack hardware.
We start from what we have and ask what each combination can *uniquely* do.

## The stack we have

Our gear naturally forms a 3-tier "body → reflex → brain" system. That's our advantage:
few teams will have a 128 GB local model server *and* an edge NPU *and* a box of sensors.

```
 BRAIN    Ascent GX10 (128 GB)   big LLM/VLM, memory, planning, ASR/TTS — slow, smart
   ▲ Wi-Fi / Ethernet
 REFLEX   RDK X5 (10 TOPS)        real-time vision, ROS 2, control loops — fast
          松果 CAM (AX630C)        self-contained eye + screen, small VLM on-device
   ▲ GPIO / I2C / UART / BLE
 BODY     ESP32 + STACK ANYWAY    sensors (gas, IMU, ToF, heart rate…) + actuators (servo, motor, relay, LED, speaker)
```

> ⏰ **Hard deadline 12/19 18:30.** Pick the idea **by tonight (12/18)**; spike its riskiest
> part before you sleep. Baseline submission (video + repo) at 12/19 17:30.

## The process (compress to ~1 hour today, whole team + agents)

1. **Inventory (15 min)** — confirm what's physically in hand. Fill the kit table in
   `docs/hardware/inventory.md`. Ideas built on "maybe" modules are risky.
2. **Combination sweep (30 min)** — go through [combination-matrix.md](combination-matrix.md).
   For each pairing, write one line: *"With X + Y we can ___ that neither can alone."*
   Agents are good at this: ask one to generate 20 lines per row of the matrix.
3. **Find the human (20 min)** — for each interesting capability, ask *who has this problem?*
   A capability without a user is a tech demo; judges want a story.
4. **Score (15 min)** — add candidates to [backlog.md](backlog.md) and score them
   (rubric below). Re-weight once `docs/competition/requirements.md` has the judging criteria.
5. **Spike (rest of day)** — top 2–3 ideas get a 1-hour "does the riskiest part work?" test
   on real hardware. Write results in the proposal file. Pick the winner from evidence.

## Scoring rubric — mirrors the official hardware-track judging

Score each 1–5, multiply by weight, total /100. See [requirements.md](../competition/requirements.md).

| Weight | Criterion | Question |
|---|---|---|
| ×6 (30%) | **Originality** | Would a judge say "还能这么玩?" Useful and fun score equally. |
| ×6 (30%) | **Physically moves** | Does something visibly move/react in the real world? (screen-only ≤ 2) |
| ×5 (25%) | **Buildable by 12/19 17:30** | Only hardware we have / can borrow? Riskiest part spike-tested? |
| ×3 (15%) | **Crowd pull** | Can a stranger at the fair try it in 10 s and want to film it? |

Gate (not scored): **no veto risk** — nothing pre-built, nothing that's just a render.

## Tips
- Physical motion (a servo turning, a light reacting) beats a screen every time in a demo.
- "Runs fully offline on our own hardware" is a strong, true pitch with a GX10.
- Keep the critical demo path short: one camera, one model call, one actuator.
