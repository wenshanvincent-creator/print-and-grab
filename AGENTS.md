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
