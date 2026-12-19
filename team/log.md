# Daily log

Newest on top. Agents: claim work here before starting (`- [agent:<name>] doing X in path/`).

## 2026-12-19
- [agent:claude] proposal: PrintPost 打印取件分拣站 → docs/ideas/proposals/print-farm-sorter.md. Found official Panthera URDF + MuJoCo scene in HighTorque-Robotics/Panthera-HT_SDK.
- [agent:claude] vertical-niche scan (open-source + forum pain points + cross-scoring) → docs/ideas/vertical-scan.md
- ⏸ Dental follow-light on hold; team re-thinking the scenario. **Physical state at handoff:** arm locked in the `work` pose (J1–J6 holding), PineaCAM #1 gripped in the gripper, `mouth_stream.py` running on the CAM. Stop it with `edge/pineacam/cam_ctl.sh stop`.
- ✅ **Dental follow-light: first live follow works** (CAM mouth tracking → J4/J5 wrist visual servo). See the proposal's "Spike results".
- **Project chosen: dental follow-light** (ADR 0002). [agent:claude] building the CAM mouth tracking (edge/pineacam/) + follow controller (edge/panthera/).
- Deadline for our team extended to **12/20 noon** (per team). STACK ANYWAY kit arrived; we decided not to use it.
- STACK ANYWAY kit no longer available: removed from inventory. Panthera arm + Mini Pi biped added. PineaCAM in hand (USB network, 10.171.29.1).
- [agent:claude] Panthera arm SDK bring-up in edge/panthera/ + docs/hardware/devices/panthera-arm.md: board + 7 motors read OK; gripper (ID 7) + wrist (ID 6) motion tests passed; joints 1-5 not moved yet.

## 2026-12-18
- [agent:claude] writing proposals for control ring + first-person memory in docs/ideas/proposals/ (branch claude/ring-and-memory-proposals)
- Team direction: serious products, not playful/meme builds. Desk bureaucrat / mood creature dropped.
- Repo scaffolded: inventory, module catalog CSV, ideation process, combination matrix.
- Competition PDF extracted → `docs/competition/requirements.md`. **Deadline 12/19 18:30.**
- Backlog re-scored with official weights (originality 30 / moves 30 / build 25 / crowd 15).
- TODO today: **apply for the TokenPay APP URL** (0–24 h activation) if we might do TokenPay.
- TODO today: everyone registers an OpenDev account with their signup email ($300 credit).
- TODO tonight: choose the idea; spike the riskiest part.
- TODO: pick up 松果 CAM, GX10, STACK ANYWAY kit; record the kit's 45 modules in inventory.
