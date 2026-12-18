# First-person memory — searchable personal memory, fully offline

**Owner:** _unassigned_ · **Status:** proposal · **Style:** 虚实跨界派 (hardware + LLM agent)
**Compare with:** [control-ring.md](control-ring.md)

## One sentence
You can ask "where did I leave my keys?" or "what did the mentor say about servos?" because a
chest camera records what you see, a local multimodal model on the GX10 turns it into searchable
memories, and an AI agent finds the answer — **without anything leaving our own hardware**.

Inspired by the "EEG + smart glasses + multimodal model + agent memory" concept, rebuilt with what we
actually have:

| Concept | Our version | Honest gap |
|---|---|---|
| Smart glasses camera | **松果 CAM** clipped to the chest, on a power bank | Not glasses; bulkier |
| EEG "this moment mattered" | **Ring tap** (bookmark) + **heart-rate spike** (MAX30102) | Not brain signals — call it "attention tagging" |
| Cloud multimodal model | Open VLM on the **GX10**, e.g. **MiniCPM-V by OpenBMB** (event sponsor, also makes the 松果 CAM) | None; 128 GB is plenty |
| Agent memory | Captions + embeddings + search tools + LLM agent on the GX10 | — |

## Demo script (30 seconds at the booth)
1. Before judging, the wearer walks around the venue for 10–15 minutes (tables, posters, people, objects).
2. A judge asks out loud: *"What was on the table next to the entrance?"*
3. The screen shows the agent's answer **plus the matching frames and timestamps**.
4. Second question: *"When did I tap the ring?"* — the bookmarked moments come up first.
5. Tagline on screen: **0 bytes sent to the cloud.**

## Build levels

| Level | What works | Cut-off |
|---|---|---|
| **L0** | Frames from the 松果 CAM (or the fallback camera) arrive at the GX10 every few seconds | 12/18 night |
| **L1** | GX10 captions each frame with a VLM, stores captions + embeddings; a text search box returns frames | 12/19 noon |
| **L2** | Agent: LLM with `search_memory(query, time_range)` and `get_frames(ids)` tools answers natural questions; timeline UI | 12/19 16:00 |
| L3 (stretch) | Voice questions (speech-to-text on the GX10); ring tap + heart-rate bookmarks boost ranking | if time is left |
| L4 (stretch) | On-device captioning on the 松果 CAM (AX630C), sending only text — privacy story | only if its SDK allows |

## Hardware

| Item | Inventory status | Role |
|---|---|---|
| 松果 CAM | to pick up | Wearable first-person camera, Wi-Fi |
| Power bank + clip/lanyard | team's own | Powers the CAM while walking |
| GX10 | to pick up | VLM captioning, embeddings, vector search, agent LLM, speech-to-text |
| XIAO ESP32-S3 + touch pad (ring) | catalog — maybe; venue lab | Bookmark tap (shared with the control-ring idea) |
| MAX30102 heart-rate sensor | catalog — maybe | Attention tagging |
| Laptop / screen | team's own | Timeline + Q&A UI for judges |

**Missing hardware (risk):** we don't know yet whether the 松果 CAM can **stream or upload frames**
to another machine, or how long it runs on battery. Fallback cameras: RDK X5 + MIPI camera in a
bag (heavy), or a phone on a lanyard (works, but weakens the hardware story).

## Architecture
```
 WEARER                                   GX10 (all local)
 松果 CAM ─ frame every 2–5 s ─Wi-Fi─►  ingest API ─► drop near-duplicate frames
 ring tap / heart-rate spike ─────────►   bookmark events
                                          │
                                          ├─► VLM caption (MiniCPM-V / Qwen-VL class model)
                                          ├─► text embeddings (+ optional image embeddings)
                                          ├─► store: SQLite + vector index (frames on disk)
                                          └─► agent LLM with tools:
                                                search_memory(query, time_range)
                                                get_frames(ids), list_bookmarks()
 judge's question (typed or voice) ──────►  answer + frames + timestamps ─► timeline UI
```
- Serving: vLLM or llama.cpp on the GX10; a small FastAPI service glues ingest, store and agent together.
- Retrieval: hybrid (keyword + vector) over captions, re-ranked by time and bookmarks.
- Privacy controls for the demo: a visible "recording" LED and a "forget last 10 minutes" button.

## Riskiest assumptions + spike plan
| # | Assumption | 1-hour test | Result |
|---|---|---|---|
| 1 | 松果 CAM can send frames to the GX10 | Read its SDK/docs; ask at the OpenBMB booth; grab a frame over Wi-Fi | |
| 2 | VLM captioning keeps up (≥ 1 frame per 3 s) | Run a VLM on the GX10 over 50 sample photos, time it | |
| 3 | Captions are good enough to answer "what was on the table" | Take 30 photos around the venue, ask 10 questions, count correct answers | |
| 4 | The GX10 is set up and reachable on the venue network | Pick it up, boot, SSH in, check the model download speed | |

## Who does what (suggested)
- **Capture:** 松果 CAM → GX10 upload (`edge/pineacam/`)
- **Model serving:** VLM + LLM + embeddings on the GX10 (`server/gx10/`)
- **Agent + retrieval:** tools, ranking, bookmark boost (`server/gx10/`)
- **UI + demo:** timeline, Q&A screen, demo walk route, video

## Score (official weights)
| Originality ×6 | Moves ×6 | Buildable ×5 | Crowd ×3 | /100 |
|---|---|---|---|---|
| 4 | 1 | 3 | 3 | **54** |

Weakest spot: **"physically moves" (30%)** — nothing moves, so judges may see it as mostly software.
Strongest spots: a real product with a clear user, impressive offline AI, and a perfect fit for the
OpenBMB sponsor hardware. Unknown CAM streaming is the biggest build risk.

## Comparison at a glance

| | Control ring | First-person memory |
|---|---|---|
| Total score (our guess) | **86** | 54 |
| Physically moves | strong (servos, lamp, fan) | none |
| Uses the GX10 | optional (L4) | core |
| Biggest unknown | do we have an ESP32 + motion sensor? | can the 松果 CAM stream frames? |
| Minimum shippable | L1: ring + 3D model + pan-tilt twin | L1: frames → captions → search box |
| Shared part | the ring (a tap = bookmark) | the ring (a tap = bookmark) |
