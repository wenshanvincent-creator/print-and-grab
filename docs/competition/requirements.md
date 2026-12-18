# HackFlows S1 — competition requirements

Extracted from `docs/source/HackFlows_S1_选手赛题与攻略精选版_19页.pdf` (2026-12-18).
If anything here conflicts with an official announcement in the group chat, the announcement wins.

## ⏰ Deadlines (the only section you must memorize)

| When | What |
|---|---|
| 12/18 (Fri) 13:00 | Build starts |
| 12/18 18:30 | Submission channel opens (AdventureX Gallery) |
| **12/18 today** | **Apply for the TokenPay APP URL** — it takes 0–24 h to activate |
| 12/19 (Sat) 17:30 | **Upload a safe "baseline" submission** (strongly recommended; can overwrite until 18:30) |
| **12/19 (Sat) 18:30** | **HARD DEADLINE — repo locked, automatic scoring runs.** One submission per team, by the captain |
| 12/19 evening | Pitch shortlist announced |
| 12/20 (Sun) 09:00 | **Hardware live judging** at the booth (judges handle it) + Agent pitches |
| 12/20 09:00–12:00 | TokenPay "green lane" (instant APP URL + ¥30 trial credit) for teams not on the pitch list |
| 12/20 13:00 | Fair (游园会): crowd-favorite TOP 5 voting + final TokenPay ranking |
| 12/20 17:30 | Awards. Borrowed venue hardware returned after the event |

Venue hours: 09:00 open, 18:30 close every day. Look after your own gear when you leave.

## Tracks — one team locks one main track

1. **Agent track** (iFlytek AStudio × Spark-X2.6): groups A (finance), B (research), Open. Not our focus.
2. **Hardware track — no set topic.** *"能通电，能运行，能让人停下来看一眼"* — it has to power on, it has to run, and it has to make people stop and look. Three styles:
   - **硬核实用派 (hardcore practical)** — edge devices and embodied prototypes: an offline smart terminal, a micro robot arm, an embodied robot, a desk productivity gadget. Solves a real pain point.
   - **赛博整活派 (cyber prank / joy)** — "useless" gadgets and emotional devices: absurd machines and physical toys with no practical purpose that make people say "you can do that?!"
   - **虚实跨界派 (physical-digital crossover)** — hardware wired into an LLM Agent or real **TokenPay** payments.
   - Rules: loose wires and rough, hacked-together enclosures are fine. Native builds and open-source mods made during the 48 h are encouraged.
3. **TokenPay special track** (TokenDance) — **stacks on top of any project**, hardware included. Separate ¥6,000 pool.

## Hardware track judging (live, 12/20, judges handle the device)

| Weight | Criterion | What it means for us |
|---|---|---|
| **30%** | Original idea / imagination (useful and fun score equally) | Novelty matters as much as usefulness |
| **30%** | Really moves in the physical world (loose wires/rough builds OK) | **Something must physically move or react.** Screens alone lose points |
| **25%** | Engineering cleverness + 48 h completion | Working end to end > ambitious and half-done |
| **15%** | Live interaction + crowd appeal at the fair | A stranger can try it in 10 s |

**Veto (instant disqualification):** pure 3D renders or concept images; using commercial
products or previously awarded work as the prototype. Pure PPT, or reusing an old project, is also banned.

## TokenPay track (optional add-on, worth doing)

Required — all three, or the entry isn't scored:
1. **OAuth** — connect the TokenPay OAuth login so users link their Token wallet in one click and the callback returns an API key.
2. **Unique APP URL** — every LLM request header must carry the APP URL bound in the backend (the proof of usage attribution). ⚠️ **It can't be changed after binding.** A wrong or unbound URL means usage isn't counted.
3. **Low balance → top up + retry** — when the balance runs out, the UI shows a top-up prompt and automatically retries the original request after payment.
- Bonus: show the discount, check the balance, redeem credit.

Scoring: 40% real attributed usage (backend data) · 25% integration depth · 20% product creativity + live appeal · 15% code quality and stability.
Faking usage = score zeroed. **A team that wins a main-track prize can't also take a TokenPay prize.**
Admin tip: the TokenPay backend has a "copy full integration info for AI" button — paste it into an agent.

> ⚠️ Conflict to resolve: TokenPay counts **cloud LLM calls through its gateway**, while our
> GX10 runs models **locally**. If we do TokenPay, the "brain" calls go (partly) through the
> TokenPay API, and the GX10 handles local perception/vision. Decide this in `docs/decisions/`.

## What to submit (AdventureX Gallery, by 12/19 18:30)

Everyone:
- [ ] Team info + locked main track (Hardware)
- [ ] **Public source repo** (this GitHub repo) or an accessible deployment package
- [ ] **1–3 minute unedited live screen/camera recording** of the real thing

Hardware track also:
- [ ] **Video of the real device powered on and running** — the physical object must visibly work and respond
- [ ] **Hardware design + module list (BOM)** summary
- [ ] Source code for the AI / TokenPay software parts

TokenPay (if we enter):
- [ ] The unique APP URL bound in the backend
- [ ] A self-check that all 3 required integrations work

## Prizes
- Hardware track: ¥2,000 / ¥1,000 / ¥500, plus OpenDev credit $600 / $400 / $200
- TokenPay: ¥3,000 / ¥2,000 / ¥1,000 (not stackable with main-track prize winners)
- Fair crowd favorite: #1 ¥500 cash; #2–5 compute credit
- Gallery community vote: AdventureX trophy + 少数派 memberships (each person gets 3 votes, max 1 per project, closes before the 12/20 awards)
- OpenDev special: 2 extra places per track, $200 Dev Credit each

## Free resources
- **$300 OpenDev credit per person** ($150 on 12/18 + $150 on 12/19), sent to your signup email — **register an OpenDev account with your signup email**
- iFlytek AStudio + Spark-X2.6 (1M context); OpenBMB edge models (local 4B)
- TokenPay API docs + ~¥30 trial credit per team
- **On-site hardware lab (Zone C):** borrow MCU dev boards, multimodal sensors, servo modules, plus soldering tools and multimeters. Use your participant badge; return everything on 12/20. → **This extends our inventory.**
- Mentors for hardware, agents, and business architecture walk the floor

## Talks / workshops
- 12/18 14:00 OpenBMB — edge LLMs in practice (relevant to 松果 CAM)
- 12/18 16:00 iFlytek — core AI capabilities and tool empowerment
- 12/19 14:00 TokenPay — AI payments and business-loop integration (go if we do TokenPay)
- 12/19 16:00 Tencent Cloud TDP — cloud platform capabilities and special guidance

## Integrity rules
- One team, one main track
- **All core logic and hardware prototypes are built from scratch during the event**, or refactored from open-source bases. Pre-built projects are banned
- Intellectual property belongs entirely to the team
- Post build-log or fail-log content on Zhihu with #HackFlows for an official traffic boost (optional)
