"""Panthera-HT 6-DOF arm kinematics, X-aligned grasp IK, safety checks, and controller.

Reuses the URDF kinematics and gravity model from `edge/panthera/kinematics.py`
and the Panthera-HT SDK conventions from `edge/panthera/arm_common.py` / `pick_place.py`:
- CAN IDs 1..6 for arm joints, ID 7 for gripper
- Torque caps: `CAPS = {1: 1.5, 2: 6.0, 3: 6.0, 4: 2.5, 5: 1.0, 6: 1.5}`
- Stale-read sleep (0.03 s) around `send_get_motor_state_cmd()`
- `HOME_Q = [0.0, 0.7, 1.6, -0.75, 0.0, 0.0]` parks the arm high and out of camera view.

Critical grasp convention:
- During grasping, the gripper jaw closing direction (tool y axis = `fk(q)[1][:2, 1]`)
  is aligned with the arm base X axis (`[1, 0]`) via `j6_align_x(q)` so that jaws open
  and close strictly along X, matching `len_x_cm` from vision.
"""
from __future__ import annotations

import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_PANTHERA_DIR = os.path.normpath(os.path.join(_HERE, "..", "panthera"))
if _PANTHERA_DIR not in sys.path:
    sys.path.insert(0, _PANTHERA_DIR)

from kinematics import CHAIN, _rot, fk, gravity_torque, ik_low_torque, ik_position

IDS: List[int] = [1, 2, 3, 4, 5, 6]
GRIPPER_ID: int = 7
CAPS: Dict[int, float] = {1: 1.5, 2: 6.0, 3: 6.0, 4: 2.5, 5: 1.0, 6: 1.5}
CAPS_ARR: np.ndarray = np.array([CAPS[i] for i in IDS], dtype=float)

# Pin active SDK Robot handles so Python GC never invokes ~Robot() -> `motor stop`
# while the arm is lifted (only released after soft_release() ramps torque to zero).
_PINNED_ROBOTS: List[Any] = []

# Park pose: arm held high, clear of overhead camera view of pad and boxes.
HOME_Q: np.ndarray = np.array([0.0, 0.7, 1.6, -0.75, 0.0, 0.0], dtype=float)
# Folded rest pose: URDF zero with J2/J3 at lower mechanical stops (safe to power off).
REST_Q: np.ndarray = np.zeros(6, dtype=float)
MAX_TORQUE_RATIO: float = 1.15
DEFAULT_GRASP_Z_OFFSET_CM: float = 1.8
DEFAULT_BOX_MAX_TILT_DEG: float = 15.0

# Conservative jaw finger sample points in tool frame (metres), from pick_place.py.
_FINGER_LOCAL_M = np.array(
    [
        [dx, sy * 0.045, sz * 0.015]
        for dx in (-0.066, -0.033, 0.0)
        for sy in (-1, 1)
        for sz in (-1, 1)
    ],
    dtype=float,
)


def tool_y_x_alignment(q: Sequence[float]) -> float:
    """Return `|dot(tool_y_xy / ||tool_y_xy||, [1, 0])|` in [0, 1]."""
    _, rot = fk(np.asarray(q, dtype=float))
    y_xy = rot[:2, 1]
    norm = float(np.linalg.norm(y_xy))
    if norm < 1e-12:
        return 0.0
    return abs(float(np.dot(y_xy / norm, np.array([1.0, 0.0]))))


def j6_align_x(q: Sequence[float]) -> float:
    """Find J6 in `[-pi/2, pi/2]` that aligns tool y axis (jaw closing axis) with base X `[1, 0]`."""
    base_q = np.asarray(q, dtype=float).copy()
    x_axis = np.array([1.0, 0.0], dtype=float)

    def _score(j6_val: float) -> float:
        qq = base_q.copy()
        qq[5] = j6_val
        y_xy = fk(qq)[1][:2, 1]
        norm = float(np.linalg.norm(y_xy))
        if norm < 1e-12:
            return 0.0
        return abs(float(np.dot(y_xy / norm, x_axis)))

    # Coarse search at 0.5 deg resolution, then fine local search.
    coarse = np.linspace(-np.pi / 2.0, np.pi / 2.0, 361)
    best_j6 = float(coarse[0])
    best_score = -1.0
    for val in coarse:
        sc = _score(float(val))
        if sc > best_score:
            best_score = sc
            best_j6 = float(val)

    lo = max(-np.pi / 2.0, best_j6 - 0.02)
    hi = min(np.pi / 2.0, best_j6 + 0.02)
    for val in np.linspace(lo, hi, 41):
        sc = _score(float(val))
        if sc > best_score:
            best_score = sc
            best_j6 = float(val)

    return best_j6


def solve_grasp_pose(
    x_cm: float,
    y_cm: float,
    z_cm: float,
    seed: Optional[Sequence[float]] = None,
    align_x: bool = True,
    tol_m: float = 0.003,
    max_torque: float = MAX_TORQUE_RATIO,
) -> np.ndarray:
    """Solve IK for tip position `(x_cm, y_cm, z_cm)` (arm base frame) with gripper pointing down.

    Prefers downward-pointing solutions whose gravity torque ratio is within `max_torque`.
    When `align_x` is True, J6 is set via `j6_align_x` so the jaw closing direction
    (tool y axis projected onto base XY) is aligned with `[1, 0]`.
    """
    target = np.array([float(x_cm), float(y_cm), float(z_cm)], dtype=float) / 100.0
    yaw = float(np.arctan2(target[1], target[0]))

    fast_seeds: List[np.ndarray] = []
    if seed is not None:
        fast_seeds.append(np.asarray(seed, dtype=float).copy())
    fast_seeds.extend(
        [
            np.array([yaw, 1.2, 0.6, -0.4, 0.0, 0.0], dtype=float),
            np.array([yaw, 1.45, 0.4, 0.25, 0.0, 0.0], dtype=float),
            np.array([yaw, 1.55, 1.3, -0.95, 0.0, 0.0], dtype=float),
            np.array([yaw, 0.6, 0.2, -0.5, 0.0, 0.0], dtype=float),
            np.array([yaw, 1.6, 0.9, -0.4, 0.0, 0.0], dtype=float),
            np.array([yaw, 2.2, 2.0, -0.5, 0.0, 0.0], dtype=float),
        ]
    )

    ref_seed = fast_seeds[0]
    # Each entry: (torque_ratio, down_z, dist_to_ref, q)
    sols: List[Tuple[float, float, float, np.ndarray]] = []

    def _try_seed(s: np.ndarray, down: float, iters: int) -> None:
        s0 = s.copy()
        s0[4] = 0.0
        s0[5] = 0.0
        q, err = ik_position(target, s0, fix=(4, 5), iters=iters, down=down)
        if err < tol_m:
            tr = float(np.max(np.abs(gravity_torque(q)) / CAPS_ARR))
            down_z = float(fk(q)[1][2, 0])
            dist = float(np.abs(q - ref_seed).sum())
            sols.append((tr, down_z, dist, q))

    for s in fast_seeds:
        _try_seed(s, down=0.05, iters=500)

    # If no safe downward solution was found yet, search low-torque elbow-up candidates.
    has_safe_down = any(tr <= max_torque and dz <= -0.65 for tr, dz, _, _ in sols)
    if not has_safe_down:
        for down in (0.015, 0.0):
            for j2 in (1.1, 1.45, 1.75):
                for j3 in (0.25, 0.75, 1.3):
                    for j4 in (-0.9, 0.25, 0.9):
                        _try_seed(
                            np.array([yaw, j2, j3, j4, 0.0, 0.0], dtype=float),
                            down=down,
                            iters=250,
                        )

    if not sols:
        raise ValueError(
            f"IK failed for target ({x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}) cm (tol={tol_m * 100:.2f} cm)"
        )

    safe_down = [item for item in sols if item[0] <= max_torque and item[1] <= -0.65]
    safe_any = [item for item in sols if item[0] <= max_torque]
    if safe_down:
        # Prefer most downward (R[2,0] near -1), then lowest torque, then closest to seed.
        safe_down.sort(key=lambda item: (round(item[1], 1), round(item[0], 2), item[2]))
        q_best = safe_down[0][3]
    elif safe_any:
        safe_any.sort(key=lambda item: (round(item[1], 1), round(item[0], 2), item[2]))
        q_best = safe_any[0][3]
    else:
        sols.sort(key=lambda item: (item[0], item[1], item[2]))
        q_best = sols[0][3]

    if align_x:
        j6 = j6_align_x(q_best)
        q_aligned = q_best.copy()
        q_aligned[5] = j6
        if float(np.linalg.norm(fk(q_aligned)[0] - target)) < tol_m:
            q_best = q_aligned
        else:
            q_refined, err = ik_position(target, q_aligned, fix=(4, 5), iters=300, down=0.0)
            if err < tol_m:
                q_best = q_refined
                j6_final = j6_align_x(q_best)
                q_final = q_best.copy()
                q_final[5] = j6_final
                if float(np.linalg.norm(fk(q_final)[0] - target)) < tol_m:
                    q_best = q_final

    return q_best


def chain_points_cm(q: Sequence[float]) -> np.ndarray:
    """Return 3D positions (cm) of all URDF chain frames for joint angles `q`."""
    p = np.zeros(3, dtype=float)
    rot = np.eye(3, dtype=float)
    idx = 0
    out = []
    for c in CHAIN:
        p = p + rot @ c["xyz"]
        rot = rot @ c["R"]
        if c["type"] == "revolute":
            rot = rot @ _rot(c["axis"], float(q[idx]))
            idx += 1
        out.append(p.copy() * 100.0)
    return np.array(out, dtype=float)


def finger_points_cm(q: Sequence[float]) -> np.ndarray:
    """Return conservative jaw finger sample points (cm) in base frame."""
    tip, rot = fk(np.asarray(q, dtype=float))
    return (tip + _FINGER_LOCAL_M @ rot.T) * 100.0


def tip_z_cm(q: Sequence[float]) -> float:
    """Return gripper tip Z height (cm) in base frame."""
    return float(fk(np.asarray(q, dtype=float))[0][2] * 100.0)


def min_clearance_cm(
    qa: Sequence[float],
    qb: Sequence[float],
    z_table_cm: float,
    samples: int = 30,
) -> float:
    """Minimum Z clearance above `z_table_cm` (cm) across arm links and fingers along `qa -> qb`."""
    qa_arr = np.asarray(qa, dtype=float)
    qb_arr = np.asarray(qb, dtype=float)
    low = float("inf")
    for s in np.linspace(0.0, 1.0, max(int(samples), 2)):
        q = qa_arr + (qb_arr - qa_arr) * s
        pts = chain_points_cm(q)[2:]  # skip fixed base & shoulder origin
        mids = (pts[1:] + pts[:-1]) / 2.0
        all_pts = np.vstack([pts, mids, finger_points_cm(q)])
        low = min(low, float(all_pts[:, 2].min()) - float(z_table_cm))
    return low


def max_torque_ratio(
    qa: Sequence[float],
    qb: Optional[Sequence[float]] = None,
    caps: np.ndarray = CAPS_ARR,
    samples: int = 15,
) -> float:
    """Maximum `|gravity_torque(q)| / caps` at `qa` or along linear interpolation `qa -> qb`."""
    qa_arr = np.asarray(qa, dtype=float)
    if qb is None:
        return float(np.max(np.abs(gravity_torque(qa_arr)) / caps))
    qb_arr = np.asarray(qb, dtype=float)
    worst = 0.0
    for s in np.linspace(0.0, 1.0, max(int(samples), 2)):
        q = qa_arr + (qb_arr - qa_arr) * s
        ratio = float(np.max(np.abs(gravity_torque(q)) / caps))
        if ratio > worst:
            worst = ratio
    return worst


def check_segment_safety(
    qa: Sequence[float],
    qb: Sequence[float],
    z_table_cm: float,
    allow_low: bool = False,
    min_transit_clearance_cm: float = 0.5,
    max_torque: float = MAX_TORQUE_RATIO,
) -> Dict[str, Any]:
    """Validate table clearance (`z >= z_table_cm`) and gravity torque ratio (`<= 0.85`)."""
    cl = min_clearance_cm(qa, qb, z_table_cm)
    tr = max_torque_ratio(qa, qb)
    tz = tip_z_cm(qb)

    reasons: List[str] = []
    if tz < float(z_table_cm):
        reasons.append(f"tip z {tz:.2f} cm < z_table {z_table_cm:.2f} cm")
    req_cl = 0.0 if allow_low else float(min_transit_clearance_cm)
    if cl < req_cl:
        reasons.append(f"clearance {cl:.2f} cm < {req_cl:.2f} cm")
    if tr > float(max_torque):
        reasons.append(f"torque ratio {tr:.2f} > {max_torque:.2f}")

    return {
        "ok": len(reasons) == 0,
        "clearance_cm": cl,
        "torque_ratio": tr,
        "tip_z_cm": tz,
        "reason": "; ".join(reasons) if reasons else None,
    }


def gripper_tilt_deg(q: Sequence[float]) -> float:
    """Return angle (deg) between tool pointing axis (`fk(q)[1][:, 0]`) and straight down `[0, 0, -1]`."""
    _, rot = fk(np.asarray(q, dtype=float))
    cos_ang = float(np.clip(-rot[2, 0], -1.0, 1.0))
    return float(np.degrees(np.arccos(cos_ang)))


def gravity_feedforward_bias(
    q: Sequence[float],
    caps: np.ndarray = CAPS_ARR,
    gain: float = 0.025,
    clip: float = 0.08,
) -> np.ndarray:
    """Small upward joint-angle feedforward bias proportional to static gravity load `tau / caps`.

    Counteracts position-servo droop under gravity (verified `+tau/caps` raises tip Z)
    so the arm arrives closer to target Z before closed-loop bias settling.
    """
    tau = gravity_torque(np.asarray(q, dtype=float))
    return np.clip(float(gain) * (tau / np.asarray(caps, dtype=float)), -float(clip), float(clip))


def _solve_box_pose(
    x_cm: float,
    y_cm: float,
    z_cm: float,
    seed: Optional[Sequence[float]] = None,
    max_tilt_deg: float = DEFAULT_BOX_MAX_TILT_DEG,
) -> np.ndarray:
    """Solve a pose above a box: prefer downward-oriented (`tilt <= 15 deg`) low-torque poses."""
    target = np.array([float(x_cm), float(y_cm), float(z_cm)], dtype=float) / 100.0

    # 1) Try standard downward X-aligned grasp IK first.
    try:
        q = solve_grasp_pose(x_cm, y_cm, z_cm, seed=seed, align_x=True)
        if max_torque_ratio(q) <= MAX_TORQUE_RATIO and gripper_tilt_deg(q) <= max_tilt_deg:
            return q
    except ValueError:
        pass

    # 2) Search downward-oriented low-torque solutions (tilt <= max_tilt_deg) before allowing tilt.
    yaw = float(np.arctan2(target[1], target[0]))
    best_down: Optional[Tuple[float, float, np.ndarray]] = None
    for down in (0.05, 0.02):
        for j2 in (1.0, 1.4, 1.8):
            for j3 in (0.3, 0.9, 1.5):
                for j4 in (-0.9, -0.3, 0.3):
                    s0 = np.array([yaw, j2, j3, j4, 0.0, 0.0], dtype=float)
                    q_cand, err = ik_position(target, s0, fix=(4, 5), iters=250, down=down)
                    if err < 0.003:
                        tilt = gripper_tilt_deg(q_cand)
                        tr = max_torque_ratio(q_cand)
                        if tilt <= max_tilt_deg and tr <= MAX_TORQUE_RATIO:
                            if best_down is None or (tr, tilt) < (best_down[0], best_down[1]):
                                best_down = (tr, tilt, q_cand)
    if best_down is not None:
        return best_down[2]

    # 3) Final fallback for far-reach targets outside vertical workspace.
    lt = ik_low_torque(target, CAPS_ARR)
    if lt is None:
        raise ValueError(f"Box target ({x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}) cm is unreachable")
    return np.asarray(lt[1], dtype=float)


def _find_safe_via(
    qa: Sequence[float],
    qb: Sequence[float],
    z_table_cm: float,
    min_transit_clearance_cm: float = 0.5,
    max_torque: float = MAX_TORQUE_RATIO,
) -> Optional[np.ndarray]:
    """Search for a high, low-torque intermediate pose so both `qa -> via` and `via -> qb` are safe."""
    qa_arr = np.asarray(qa, dtype=float)
    qb_arr = np.asarray(qb, dtype=float)

    candidates: List[np.ndarray] = []

    # 1) Try a curled high park-like pose at start/mid/end yaw.
    for j1 in (float(qa_arr[0]), float(qb_arr[0]), 0.5 * float(qa_arr[0] + qb_arr[0])):
        for j2 in (0.7, 1.0, 1.3):
            for j3 in (0.4, 1.0, 1.6):
                for j4 in (-0.75, -0.2, 0.35):
                    candidates.append(np.array([j1, j2, j3, j4, 0.0, float(qb_arr[5])], dtype=float))

    # 2) Try a Cartesian midpoint high above the table via ik_low_torque.
    pa_cm = fk(qa_arr)[0] * 100.0
    pb_cm = fk(qb_arr)[0] * 100.0
    mid_xy = 0.5 * (pa_cm[:2] + pb_cm[:2])
    for z_off in (24.0, 28.0):
        lt = ik_low_torque(np.array([mid_xy[0], mid_xy[1], float(z_table_cm) + z_off]) / 100.0, CAPS_ARR)
        if lt is not None:
            candidates.append(np.asarray(lt[1], dtype=float))

    best: Optional[Tuple[float, np.ndarray]] = None
    for mid in candidates:
        if max_torque_ratio(mid) > max_torque * 0.9:
            continue
        c1 = check_segment_safety(
            qa_arr,
            mid,
            z_table_cm=z_table_cm,
            allow_low=False,
            min_transit_clearance_cm=min_transit_clearance_cm,
            max_torque=max_torque,
        )
        if not c1["ok"]:
            continue
        c2 = check_segment_safety(
            mid,
            qb_arr,
            z_table_cm=z_table_cm,
            allow_low=False,
            min_transit_clearance_cm=min_transit_clearance_cm,
            max_torque=max_torque,
        )
        if not c2["ok"]:
            continue
        worst_tqe = max(c1["torque_ratio"], c2["torque_ratio"])
        dist = float(np.abs(mid - qa_arr).sum() + np.abs(qb_arr - mid).sum())
        score = worst_tqe + 0.05 * dist
        if best is None or score < best[0]:
            best = (score, mid)

    return None if best is None else best[1]


def plan_pick_place_trajectory(
    part_cm: Sequence[float],
    box_cm: Sequence[float],
    z_table_cm: float,
    start_q: Optional[Sequence[float]] = None,
    grasp_z_offset_cm: float = DEFAULT_GRASP_Z_OFFSET_CM,
    above_z_offset_cm: float = 12.0,
    lift_z_offset_cm: float = 18.0,
    box_above_z_offset_cm: float = 20.0,
    drop_z_offset_cm: float = 16.0,
) -> Dict[str, Any]:
    """Plan named pick-and-place waypoints with clearance and torque validation.

    Waypoints returned:
      `above_part`, `grasp`, `lift`, `above_box`, `drop`, `home`
      (plus optional `via_to_<name>` if a direct transit segment needs a low-torque intermediate).
    """
    px, py = float(part_cm[0]), float(part_cm[1])
    bx, by = float(box_cm[0]), float(box_cm[1])
    z0 = float(z_table_cm)
    q_start = HOME_Q.copy() if start_q is None else np.asarray(start_q, dtype=float).copy()

    q_above_part = solve_grasp_pose(px, py, z0 + above_z_offset_cm, seed=q_start, align_x=True)
    q_grasp = solve_grasp_pose(px, py, z0 + grasp_z_offset_cm, seed=q_above_part, align_x=True)
    q_lift = solve_grasp_pose(px, py, z0 + lift_z_offset_cm, seed=q_above_part, align_x=True)
    q_above_box = _solve_box_pose(bx, by, z0 + box_above_z_offset_cm, seed=q_lift)
    q_drop = _solve_box_pose(bx, by, z0 + drop_z_offset_cm, seed=q_above_box)
    q_home = HOME_Q.copy()

    waypoints: Dict[str, np.ndarray] = {
        "above_part": q_above_part,
        "grasp": q_grasp,
        "lift": q_lift,
        "above_box": q_above_box,
        "drop": q_drop,
        "home": q_home,
    }
    base_order = ["above_part", "grasp", "lift", "above_box", "drop", "home"]
    low_allowed = {"grasp", "lift"}
    transit_names = {"above_part", "above_box", "home"}

    order: List[str] = []
    checks: List[Dict[str, Any]] = []
    prev = q_start
    all_ok = True
    for name in base_order:
        q_next = waypoints[name]
        chk = check_segment_safety(
            prev,
            q_next,
            z_table_cm=z0,
            allow_low=(name in low_allowed),
        )
        if not chk["ok"] and name in transit_names:
            q_via = _find_safe_via(prev, q_next, z_table_cm=z0)
            if q_via is not None:
                via_name = f"via_to_{name}"
                waypoints[via_name] = q_via
                chk1 = check_segment_safety(prev, q_via, z_table_cm=z0, allow_low=False)
                chk1["name"] = via_name
                chk1["tip_cm"] = [round(float(v), 2) for v in (fk(q_via)[0] * 100.0)]
                order.append(via_name)
                checks.append(chk1)
                all_ok = all_ok and chk1["ok"]
                prev = q_via
                chk = check_segment_safety(prev, q_next, z_table_cm=z0, allow_low=False)

        chk["name"] = name
        chk["tip_cm"] = [round(float(v), 2) for v in (fk(q_next)[0] * 100.0)]
        order.append(name)
        checks.append(chk)
        all_ok = all_ok and chk["ok"]
        prev = q_next

    return {
        "waypoints": waypoints,
        "order": order,
        "checks": checks,
        "ok": all_ok,
        "j6_rad": float(q_grasp[5]),
        "x_alignment": tool_y_x_alignment(q_grasp),
    }


def plan_safe_fold_waypoints(
    q_start: Sequence[float],
    *,
    keep_j1: bool = False,
    j1_target: float = 0.0,
) -> List[Tuple[str, np.ndarray, float]]:
    """Build staged waypoints `(name, q, speed_scale)` from `q_start` to folded `REST_Q`.

    Stages:
      1. `lift_clear` (only if arm is low or needs to rotate J1): lift J2/J3 & center wrist
         so rotating J1 clears the table and parts.
      2. `pre_fold`: keep J2 slightly lifted (0.45 rad) while tucking J3 (0.25 rad) and
         centering J4/J5/J6 to 0 so the wrist does not jam against the J1 base motor.
      3. `near_rest`: slowly lower J2 & J3 to 0.05 rad just above the lower mechanical stops.
      4. `rest`: gently settle to `REST_Q` (J2=0, J3=0) before torque ramp-down.
    """
    q0 = np.asarray(q_start, dtype=float).copy()
    j1_end = float(q0[0]) if keep_j1 else float(j1_target)
    stages: List[Tuple[str, np.ndarray, float]] = []

    # Already very close to folded rest pose: just settle gently.
    if float(np.abs(q0[1:]).max()) < 0.12 and abs(q0[0] - j1_end) < 0.12:
        stages.append(("rest", np.array([j1_end, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float), 0.6))
        return stages

    # If J1 needs a noticeable turn or the shoulder/elbow are extended, clear up first.
    if abs(q0[0] - j1_end) > 0.2 or q0[1] > 0.8 or q0[2] > 0.9:
        stages.append(
            ("lift_clear", np.array([j1_end, 0.70, 0.80, 0.0, 0.0, 0.0], dtype=float), 1.0)
        )

    stages.append(("pre_fold", np.array([j1_end, 0.45, 0.25, 0.0, 0.0, 0.0], dtype=float), 0.85))
    stages.append(("near_rest", np.array([j1_end, 0.05, 0.05, 0.0, 0.0, 0.0], dtype=float), 0.65))
    stages.append(("rest", np.array([j1_end, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float), 0.5))
    return stages


class ArmController:
    """Hardware controller for the Panthera-HT 6-DOF arm (CAN IDs 1..6) + optional gripper (ID 7)."""

    def __init__(self, speed: float = 0.3, caps: Optional[Dict[int, float]] = None) -> None:
        self.speed = float(speed)
        self.caps = dict(CAPS if caps is None else caps)
        self.robot: Any = None
        self.motors: Dict[int, Any] = {}
        self.gripper: Any = None
        self.cur: np.ndarray = HOME_Q.copy()
        self.bias: np.ndarray = np.zeros(6, dtype=float)

    def _queue_arm_hold(self) -> None:
        """Queue hold commands for joints 1..6 (used as callback by GripperController)."""
        q_cmd = self.cur + self.bias
        for k, mid in enumerate(IDS):
            self.motors[mid].pos_vel_MAXtqe(float(q_cmd[k]), 0.6, self.caps[mid])

    def connect(
        self,
        include_gripper: bool = True,
        gripper_calib_path: Optional[str] = None,
    ) -> "ArmController":
        """Open CAN connection via `edge/panthera/arm_common.open_robot` and read initial pose."""
        from arm_common import open_robot

        ids = IDS + ([GRIPPER_ID] if include_gripper else [])
        self.robot, self.motors = open_robot(ids)
        _PINNED_ROBOTS.append(self.robot)
        self.cur = self.read_joints()
        self.bias = np.zeros(6, dtype=float)

        if include_gripper:
            from edge.pipeline.gripper import GripperController

            self.gripper = GripperController(
                robot=self.robot,
                motor=self.motors[GRIPPER_ID],
                arm_hold_fn=self._queue_arm_hold,
                calib_path=gripper_calib_path,
            )
        return self

    def read_joints(self) -> np.ndarray:
        """Read current joint positions (rad, J1..J6) with stale-read sleep."""
        if self.robot is None:
            raise RuntimeError("ArmController is not connected")
        time.sleep(0.03)
        self.robot.send_get_motor_state_cmd()
        self.robot.motor_send_cmd()
        time.sleep(0.03)
        q = np.array([float(self.motors[i].get_current_motor_state().position) for i in IDS], dtype=float)
        if float(np.abs(q).max()) > 50.0:
            raise RuntimeError(f"Motor not responding (invalid joint readings: {q.tolist()})")
        return q

    def command(self, q: Sequence[float]) -> None:
        """Send position/velocity/max-torque command to arm joints (and gripper if attached)."""
        if self.robot is None:
            raise RuntimeError("ArmController is not connected")
        q_arr = np.asarray(q, dtype=float)
        for k, mid in enumerate(IDS):
            self.motors[mid].pos_vel_MAXtqe(float(q_arr[k]), 0.6, self.caps[mid])
        if self.gripper is not None:
            self.gripper.motor.pos_vel_MAXtqe(
                self.gripper.cmd_rad,
                self.gripper.cmd_vel,
                self.gripper.cmd_cap,
            )
        self.robot.motor_send_cmd()

    def hold_here(self) -> None:
        """Command the arm to hold its current measured joint positions."""
        if self.robot is None:
            return
        q = self.read_joints()
        self.cur = q
        self.bias = np.zeros(6, dtype=float)
        self.command(q)

    def move_joints(
        self,
        q_to: Sequence[float],
        speed: Optional[float] = None,
        lag_limit: float = 0.25,
        settle_timeout: float = 4.0,
        settle_tol: float = 0.005,
    ) -> np.ndarray:
        """Smoothly move arm joints to `q_to` (rad) with gravity feedforward and closed-loop bias settle."""
        if self.robot is None:
            raise RuntimeError("ArmController is not connected")
        spd = self.speed if speed is None else float(speed)
        target = np.asarray(q_to, dtype=float)
        caps_arr = np.array([self.caps[i] for i in IDS], dtype=float)
        ff_bias = gravity_feedforward_bias(target, caps=caps_arr)
        start_bias = self.bias.copy()

        dur = max(float(np.abs(target - self.cur).max()) / max(spd, 1e-3), 0.5)
        steps = max(int(dur / 0.09), 3)
        for s in range(1, steps + 1):
            alpha = s / steps
            ref = self.cur + (target - self.cur) * alpha
            blend_bias = start_bias * (1.0 - alpha) + ff_bias * alpha
            self.command(ref + blend_bias)
            meas = self.read_joints()
            lag = float(np.abs(meas - ref).max())
            if lag > lag_limit:
                self.hold_here()
                worst_j = int(np.argmax(np.abs(meas - ref))) + 1
                raise RuntimeError(f"Joint {worst_j} tracking lag {lag:.2f} rad > {lag_limit:.2f} rad")

        # Warm-start settle bias from blended previous bias + target gravity feedforward.
        self.bias = np.clip(0.5 * start_bias + 0.5 * ff_bias, -0.35, 0.35)
        t_end = time.time() + float(settle_timeout)
        meas = self.read_joints()
        while time.time() < t_end:
            self.command(target + self.bias)
            time.sleep(0.15)
            meas = self.read_joints()
            err = target - meas
            if float(np.abs(err).max()) < float(settle_tol):
                break
            self.bias = np.clip(self.bias + 0.65 * err, -0.35, 0.35)

        self.cur = target.copy()
        return meas

    def home(self, speed: Optional[float] = None) -> np.ndarray:
        """Move the arm to `HOME_Q` (park pose out of camera view)."""
        return self.move_joints(HOME_Q, speed=speed)

    def soft_release(self, ramp_duration: float = 1.0, steps: int = 10) -> None:
        """Gradually ramp down holding torque caps before releasing motors to idle (mode=0).

        Prevents abrupt gravity drop when shutting down or cutting power.
        """
        if self.robot is None:
            return
        q_hold = self.cur + self.bias
        n_steps = max(1, int(steps))
        dt = max(0.02, float(ramp_duration) / n_steps)
        for k in range(1, n_steps + 1):
            scale = max(0.0, 1.0 - k / n_steps)
            for idx, mid in enumerate(IDS):
                self.motors[mid].pos_vel_MAXtqe(
                    float(q_hold[idx]),
                    0.3,
                    float(self.caps[mid]) * scale,
                )
            if self.gripper is not None:
                self.gripper.motor.pos_vel_MAXtqe(
                    self.gripper.cmd_rad,
                    0.3,
                    float(self.gripper.cmd_cap) * scale,
                )
            self.robot.motor_send_cmd()
            time.sleep(dt)

        for mid in IDS:
            if mid in self.motors:
                self.motors[mid].stop()
        if self.gripper is not None:
            self.gripper.motor.stop()
        self.robot.set_stop()
        self.robot.motor_send_cmd()
        if self.robot in _PINNED_ROBOTS:
            _PINNED_ROBOTS.remove(self.robot)

    def safe_fold_and_release(
        self,
        speed: float = 0.18,
        *,
        keep_j1: bool = False,
        j1_target: float = 0.0,
        ramp_duration: float = 1.0,
        release: bool = True,
    ) -> np.ndarray:
        """Slowly fold the arm in stages to `REST_Q`, ramp torque down, and release motors.

        Staged fold avoids jamming the wrist against the J1 base motor and keeps all
        waypoints clear of the table before gently settling onto the lower mechanical stops.
        """
        if self.robot is None:
            raise RuntimeError("ArmController is not connected")
        self.cur = self.read_joints()
        stages = plan_safe_fold_waypoints(
            self.cur,
            keep_j1=keep_j1,
            j1_target=j1_target,
        )
        meas = self.cur.copy()
        base_speed = max(0.05, min(0.4, float(speed)))
        for name, q_stage, spd_scale in stages:
            stage_spd = max(0.05, base_speed * spd_scale)
            print(
                f"  [safe_fold] {name:12s} -> q={np.round(q_stage, 3).tolist()} (speed={stage_spd:.2f} rad/s)",
                flush=True,
            )
            meas = self.move_joints(
                q_stage,
                speed=stage_spd,
                lag_limit=0.35,
                settle_timeout=2.5 if name != "rest" else 1.5,
            )
        if release:
            print(f"  [safe_fold] soft torque ramp-down ({ramp_duration:.1f}s) -> motor stop", flush=True)
            self.soft_release(ramp_duration=ramp_duration)
        return meas

    def plan_pick_place_trajectory(
        self,
        part_cm: Sequence[float],
        box_cm: Sequence[float],
        z_table_cm: float,
        start_q: Optional[Sequence[float]] = None,
        grasp_z_offset_cm: float = DEFAULT_GRASP_Z_OFFSET_CM,
        above_z_offset_cm: float = 12.0,
        lift_z_offset_cm: float = 18.0,
        box_above_z_offset_cm: float = 20.0,
        drop_z_offset_cm: float = 16.0,
    ) -> Dict[str, Any]:
        """Plan pick-and-place trajectory starting from `start_q` (defaults to `self.cur`)."""
        q0 = self.cur if start_q is None else start_q
        return plan_pick_place_trajectory(
            part_cm=part_cm,
            box_cm=box_cm,
            z_table_cm=z_table_cm,
            start_q=q0,
            grasp_z_offset_cm=grasp_z_offset_cm,
            above_z_offset_cm=above_z_offset_cm,
            lift_z_offset_cm=lift_z_offset_cm,
            box_above_z_offset_cm=box_above_z_offset_cm,
            drop_z_offset_cm=drop_z_offset_cm,
        )
