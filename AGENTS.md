# AGENTS.md — read this first (humans too)

This repo is team **你说得队**'s workspace for **HackFlows S1** (hardware theme: open / 不限).
It is shared by 4 humans and any number of AI coding agents (Claude Code, Codex, Cursor…).
This file tells everyone where things live and how not to step on each other.

> ⏰ **Submission deadline: officially 12/19 (Sat) 18:30; the team reports an extension to 12/20 noon. Confirm with the organisers.** Baseline upload by 17:30. Live hardware
> judging 12/20 09:00. Judges score: originality 30 · physically moves 30 · 48h completion 25 ·
> crowd appeal 15. Pure renders/concepts or pre-built work = disqualified.

## Ground truth (read before proposing anything)

| What | File |
|---|---|
| Competition rules, judging, deadlines | [docs/competition/requirements.md](docs/competition/requirements.md) |
| Hardware we actually have (and its status) | [docs/hardware/inventory.md](docs/hardware/inventory.md) |
| How we generate ideas | [docs/ideas/README.md](docs/ideas/README.md) |
| What can plug into what | [docs/ideas/combination-matrix.md](docs/ideas/combination-matrix.md) |
| Idea candidates + scores | [docs/ideas/backlog.md](docs/ideas/backlog.md) |
| Decisions already made (don't relitigate) | [docs/decisions/](docs/decisions/) |
| Who's doing what today | [team/log.md](team/log.md) |

## Core rule: hardware-first

**Never propose a project that needs hardware not listed as `in hand` or `to pick up` in
`inventory.md`.** If an idea needs something else, list it under "Missing hardware" in the
proposal and mark it a risk. We combine what we have; we don't invent and then go shopping.

## Hardware safety: Panthera arm safe retract before power-off

**Never cut power or call `robot.set_stop()` / `motor.stop()` directly while the Panthera arm is lifted** — the arm will drop under gravity and slam onto the table or J1 base.

Always fold the arm slowly to its mechanical rest pose (`REST_Q = [0, 0, 0, 0, 0, 0]`) and softly ramp down holding torque before releasing motors:

- **CLI (run when finishing a test/demo or before unplugging power):**
  ```bash
  .venv/bin/python -u -m edge.pipeline.safe_rest          # staged slow fold + soft torque ramp-down + stop
  .venv/bin/python -u -m edge.pipeline.safe_rest --keep-j1  # fold in place without rotating J1
  ```
- **Python API:**
  - `from edge.pipeline.safe_rest import safe_rest_arm; safe_rest_arm(speed=0.18)`
  - Or on an active `ArmController`: `ctrl.safe_fold_and_release(speed=0.18, ramp_duration=1.0)`

Note: `HOME_Q` (`[0, 0.7, 1.6, -0.75, 0, 0]`) is the **lifted** camera-clear park pose, NOT a power-off pose. Only `safe_rest` / `safe_fold_and_release` safely lowers to `REST_Q` and releases torque.

## Repo layout

```
docs/
  competition/   rules & judging extracted from the official PDF
  hardware/      inventory, module catalog, per-device notes, bring-up logs
  ideas/         ideation process, combination matrix, backlog, proposals/
  decisions/     ADRs: one numbered file per decision (0001-…md)
  source/        raw source files (PDF, xlsx) — gitignored, not pushed
team/            roles, daily log
firmware/esp32/  MCU code (Arduino/PlatformIO) for borrowed MCU boards
edge/panthera/   Panthera arm (HighTorque SDK) scripts + configs
edge/pipeline/   Refactored arm + PineaCAM pipeline (`calibrate`, `vision`, `arm`, `run_cycle`, `safe_rest`)
edge/rdk-x5/     RDK X5 code (ROS 2 / Python, BPU models)
edge/pineacam/   松果 CAM (AX630C) code
server/gx10/     Ascent GX10 code: local LLM/VLM serving, orchestration
```

## Working conventions for agents

1. **Claim before you work.** Add a line to `team/log.md` (`- [agent:<name>] doing X in path/`)
   so parallel agents don't collide. One agent per top-level code folder at a time.
2. **Branch per task**: `<who>/<short-topic>` → PR → a human merges. Never push to `main`.
3. **Write down what you learn about hardware** in `docs/hardware/devices/<device>.md`
   (pinouts, drivers that worked, gotchas). This is the most valuable shared memory we have.
4. **New idea?** Copy `docs/ideas/proposals/_template.md`, fill it, add a row to `backlog.md`.
5. **Decisions** go in `docs/decisions/NNNN-title.md` — short: context, decision, consequences.
6. Don't commit secrets, API keys, model weights, or anything in `docs/source/`.
7. Prefer Chinese or English — both fine; keep each file consistent.
