# 0002 — Project: dental follow-light (牙科跟随照明)

**Date:** 2026-12-19 · **Decided by:** team (in chat with agent)

> **Status: on hold (2026-12-19 evening).** The team is rethinking the scenario in a new session. The follow tech below works and can be reused.

## Context
- Hardware we actually have: Panthera arm, 3× 松果 CAM (MaixCAM2), Mac. Biped is a bonus only. STACK ANYWAY arrived but we chose not to use it. No RDK X5 / GX10.
- The PineaCAM images are soft and top out at 2560×1440, which rules out fine-detail inspection (phone-scratch grading was dropped for this reason).
  Coarse on-device models (face, hand and pose landmarks, ~50 fps) work fine.
- Our deadline was extended to 12/20 noon.
- Options we looked at: phone recycling QC (dropped: resolution), rehab reach trainer, kitting/pick-to-light, live-stream follow cam, reaction pad,
  bedridden follow-screen, assisted drinking.

## Decision
Build a **dental follow-light**: the arm holds a light, and a PineaCAM tracks the patient's mouth (face landmarks).
The arm keeps the light aimed at the mouth as the head moves. It never touches the person; it stays 30–50 cm away.

## Why
- Real, narrow pain: dentists keep re-aiming the operating light, and touching its handle breaks asepsis.
- Visual-servo following needs **no hand-eye calibration and no IK**. A blurry camera is fine for this.
- A judge opens their mouth and turns their head, and the light follows. Understood in seconds; high crowd pull.
- The same "track → follow" core carries over to bedside follow-screens, workbench lights and live-stream follow cams if we need to pivot.

## Consequences
- **Must do first:** map joints 1–5 (direction, range) with slow, small moves, then tune smooth following.
- Torque caps aren't reliable until we know the real motor models. Keep the light far from the face and keep the speed modest.
- Proposal: [docs/ideas/proposals/dental-follow-light.md](../ideas/proposals/dental-follow-light.md).
