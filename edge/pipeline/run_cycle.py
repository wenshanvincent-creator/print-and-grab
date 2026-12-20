"""Full pick-and-place work cycle CLI for the Panthera-HT + PineaCAM workcell.

Workflow:
  1) Home/park arm out of camera view;
  2) Capture one photo via PineaCAM (`grab_frame`) or load `--img` for offline/dry-run;
  3) Run `vision.detect_scene(img, calib)` using `Calibration.load(calib_path)` to detect
     numbered parts (inside dark area), numbered boxes (outside dark area), and
     odd->odd / even->even assignments;
  4) Select target part(s) (`--part-id N`, `--all`, or default first assigned part);
  5) Before moving, pre-compute gripper plan (`shrink_cm = 8 - len_x_cm`, `target_rad`)
     and validate the pick-and-place trajectory (clearance, torque ratio, J6 X-alignment);
  6) Execute: open gripper -> move above part (J6 aligned to X) -> descend -> close
     gripper by `shrink_cm` -> lift -> move above assigned box -> drop/open -> home.

Usage:
    python -m edge.pipeline.run_cycle --dry-run --img snap.jpg --calib edge/pipeline/calib.json
    python -m edge.pipeline.run_cycle --calib edge/pipeline/calib.json --all
"""
from __future__ import annotations

import argparse
import inspect
import json
import os
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

# Ensure repository root is importable when invoked as a script.
_REPO_ROOT = str(Path(__file__).resolve().parents[2])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from edge.pipeline.arm import ArmController, HOME_Q, plan_pick_place_trajectory
from edge.pipeline.calibrate import Calibration, DEFAULT_CALIB_PATH
from edge.pipeline.camera import DEFAULT_CAM_IP, grab_frame, load_frame
from edge.pipeline.gripper import DEFAULT_GRIP_MARGIN_CM, compute_gripper_plan
from edge.pipeline.vision import detect_scene, draw_debug


def _emit_state(state_file: Optional[str], state: Dict[str, Any]) -> None:
    """Atomically write live cycle telemetry JSON for the PrintDock frontend."""
    if not state_file:
        return
    try:
        state["updated_at"] = round(time.time(), 3)
        p = Path(state_file)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(p.suffix + ".tmp")
        with tmp.open("w", encoding="utf-8") as f:
            json.dump(state, f, ensure_ascii=False)
        os.replace(str(tmp), str(p))
    except Exception:
        pass


def _save_debug_image(img: Any, scene: Dict[str, Any], calib: Calibration, out_path: str) -> None:
    """Call `vision.draw_debug` and ensure the rendered debug image is written to `out_path`."""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)

    sig = inspect.signature(draw_debug)
    params = list(sig.parameters.keys())
    kwargs: Dict[str, Any] = {}
    if "out_path" in params:
        kwargs["out_path"] = str(out)
    elif "save_path" in params:
        kwargs["save_path"] = str(out)
    elif "path" in params:
        kwargs["path"] = str(out)

    if "calib" in params:
        kwargs["calib"] = calib

    vis_img = draw_debug(img, scene, **kwargs)
    if not out.exists() and vis_img is not None:
        import cv2

        cv2.imwrite(str(out), vis_img)


def select_targets(
    scene: Dict[str, Any],
    part_id: Optional[int] = None,
    process_all: bool = False,
) -> List[Tuple[Dict[str, Any], Dict[str, Any]]]:
    """Select `(part, box)` pairs from `detect_scene` output according to CLI flags."""
    parts_by_id = {int(p["id"]): p for p in scene.get("parts", [])}
    boxes_by_id = {int(b["id"]): b for b in scene.get("boxes", [])}

    assigned_pairs: List[Tuple[Dict[str, Any], Dict[str, Any]]] = []
    seen_parts = set()

    # Prefer explicit `assignments` list if present, preserving part_id ordering.
    for asgn in scene.get("assignments", []):
        if asgn.get("part_id") is None or asgn.get("box_id") is None:
            continue
        pid = int(asgn["part_id"])
        bid = int(asgn["box_id"])
        if pid in parts_by_id and bid in boxes_by_id and pid not in seen_parts:
            assigned_pairs.append((parts_by_id[pid], boxes_by_id[bid]))
            seen_parts.add(pid)

    # Fallback to `part["box_id"]` if assignments list was empty.
    if not assigned_pairs:
        for p in sorted(scene.get("parts", []), key=lambda item: int(item["id"])):
            bid = p.get("box_id")
            if bid is not None and int(bid) in boxes_by_id:
                assigned_pairs.append((p, boxes_by_id[int(bid)]))

    if part_id is not None:
        pid = int(part_id)
        for p, b in assigned_pairs:
            if int(p["id"]) == pid:
                return [(p, b)]
        if pid in parts_by_id:
            raise ValueError(f"Part #{pid} has no assigned box")
        raise ValueError(f"Part #{pid} not found in detected parts: {sorted(parts_by_id.keys())}")

    if not assigned_pairs:
        return []

    if process_all:
        return assigned_pairs
    return [assigned_pairs[0]]


def parse_work_roi(raw: Optional[str]) -> Optional[Tuple[int, int, int, int]]:
    """Parse `--work-roi` formatted as `x0,y0,w,h` into a 4-tuple of ints."""
    if raw is None:
        return None
    parts = [p.strip() for p in str(raw).split(",")]
    if len(parts) != 4:
        raise ValueError(f"--work-roi must have 4 comma-separated integers x0,y0,w,h, got: {raw!r}")
    x0, y0, w, h = (int(p) for p in parts)
    if w <= 0 or h <= 0:
        raise ValueError(f"--work-roi width and height must be positive, got: {(x0, y0, w, h)}")
    return (x0, y0, w, h)


def parse_work_area_cm(raw: Optional[str]) -> Optional[Tuple[float, float, float, float]]:
    """Parse `--work-area-cm` formatted as `xmin,xmax,ymin,ymax` into a 4-tuple of floats."""
    if raw is None:
        return None
    parts = [p.strip() for p in str(raw).split(",")]
    if len(parts) != 4:
        raise ValueError(
            f"--work-area-cm must have 4 comma-separated numbers xmin,xmax,ymin,ymax, got: {raw!r}"
        )
    x_min, x_max, y_min, y_max = (float(p) for p in parts)
    if x_max <= x_min or y_max <= y_min:
        raise ValueError(f"--work-area-cm bounds invalid: {(x_min, x_max, y_min, y_max)}")
    return (x_min, x_max, y_min, y_max)


def run_cycle(
    calib_path: str = str(DEFAULT_CALIB_PATH),
    img_path: Optional[str] = None,
    cam_ip: str = DEFAULT_CAM_IP,
    debug_out: Optional[str] = None,
    part_id: Optional[int] = None,
    process_all: bool = False,
    grip_margin_cm: float = DEFAULT_GRIP_MARGIN_CM,
    dry_run: bool = False,
    speed: float = 0.3,
    grasp_z_offset_cm: float = 1.8,
    above_z_offset_cm: float = 12.0,
    lift_z_offset_cm: float = 18.0,
    box_above_z_offset_cm: float = 20.0,
    drop_z_offset_cm: float = 16.0,
    squeeze_cap: float = 0.45,
    hold_cap: float = 0.35,
    work_roi: Optional[Tuple[int, int, int, int]] = None,
    work_area_cm: Optional[Tuple[float, float, float, float]] = None,
    sort_by: str = "auto",
    min_box_area_cm2: Optional[float] = None,
    safe_rest_on_exit: bool = False,
    offset_xy_cm: Tuple[float, float] = (0.0, 0.0),
    keyframes_dir: Optional[str] = None,
    state_file: Optional[str] = None,
    close_scale: float = 0.5,
) -> Dict[str, Any]:
    """Execute one full work cycle (or dry-run planning pass) and return a structured summary."""
    arm: Optional[ArmController] = None
    live: Dict[str, Any] = {
        "stage": "homing",
        "dry_run": dry_run,
        "parts": [],
        "boxes": [],
        "assignments": [],
        "total_targets": 0,
        "completed_parts": [],
        "bin_counts": {},
        "active_part_id": None,
        "active_box_id": None,
        "len_x_cm": None,
        "shrink_cm": None,
        "target_open_cm": None,
        "gripper_width_cm": 8.0,
        "x_alignment": 1.0,
        "torque_ratio": 0.42,
        "tip_cm": [17.4, 0.0, 53.3],
        "debug_out": debug_out,
        "error": None,
    }

    try:
        # 1) Home/park arm out of camera view.
        print("1) Home/park arm out of camera view", flush=True)
        _emit_state(state_file, live)
        if dry_run:
            print(f"   [dry-run] skipping hardware connect; assuming HOME_Q={HOME_Q.round(3).tolist()}", flush=True)
        else:
            arm = ArmController(speed=speed).connect(include_gripper=True)
            arm.home(speed=speed)
            print("   arm parked at HOME_Q", flush=True)

        # 2) Capture one photo (or load offline image).
        print("2) Acquire workspace image", flush=True)
        live["stage"] = "capturing"
        _emit_state(state_file, live)
        if img_path is not None:
            frame_path = str(img_path)
            print(f"   loading image: {frame_path}", flush=True)
        else:
            tmp_dir = tempfile.mkdtemp(prefix="hackflows_cycle_")
            frame_path = os.path.join(tmp_dir, "scene.jpg")
            grab_frame(frame_path, cam_ip=cam_ip)
            print(f"   captured frame: {frame_path}", flush=True)
        img = load_frame(frame_path)

        # 3) Load calibration and detect scene (workpieces + boxes + odd/even assignments).
        print("3) Detect scene (parts, boxes, odd/even assignments)", flush=True)
        calib = Calibration.load(calib_path)
        effective_work_roi = work_roi
        if effective_work_roi is None and work_area_cm is not None:
            h_img, w_img = img.shape[:2]
            effective_work_roi = calib.work_roi_px(w_img, h_img, work_area_cm=work_area_cm)
        detect_kwargs: Dict[str, Any] = {"sort_by": sort_by}
        if effective_work_roi is not None:
            detect_kwargs["work_roi"] = effective_work_roi
        if min_box_area_cm2 is not None:
            detect_kwargs["min_box_area_cm2"] = min_box_area_cm2
        scene = detect_scene(img, calib, **detect_kwargs)
        print(
            f"   detected {len(scene.get('parts', []))} part(s), "
            f"{len(scene.get('boxes', []))} box(es), "
            f"{len(scene.get('assignments', []))} assignment(s)",
            flush=True,
        )
        if debug_out:
            _save_debug_image(img, scene, calib, debug_out)
            print(f"   saved debug image: {debug_out}", flush=True)

        # 4) Select target part(s).
        targets = select_targets(scene, part_id=part_id, process_all=process_all)
        live["stage"] = "detected"
        live["parts"] = scene.get("parts", [])
        live["boxes"] = scene.get("boxes", [])
        live["assignments"] = scene.get("assignments", [])
        live["total_targets"] = len(targets)
        _emit_state(state_file, live)
        if not targets:
            print("   no assigned parts to process; cycle complete.", flush=True)
            if arm is not None:
                if safe_rest_on_exit:
                    arm.safe_fold_and_release()
                else:
                    arm.hold_here()
            return {
                "dry_run": dry_run,
                "scene": scene,
                "executed": [],
                "ok": True,
            }

        executed: List[Dict[str, Any]] = []
        all_ok = True

        for idx, (part, box) in enumerate(targets, start=1):
            pid = int(part["id"])
            bid = int(box["id"])
            part_xy = [
                round(float(part["arm_cm"][0]) + float(offset_xy_cm[0]), 3),
                round(float(part["arm_cm"][1]) + float(offset_xy_cm[1]), 3),
            ]
            box_xy = box["arm_cm"]
            len_x_cm = float(part["len_x_cm"])

            offset_note = (
                f" (raw {part['arm_cm']} + offset {list(offset_xy_cm)})"
                if (offset_xy_cm[0] != 0.0 or offset_xy_cm[1] != 0.0)
                else ""
            )
            print(
                f"4.{idx}) Target part #{pid} at arm {part_xy} cm{offset_note} (len_x={len_x_cm:.2f} cm) "
                f"-> box #{bid} at arm {box_xy} cm",
                flush=True,
            )

            # 5) Pre-compute gripper plan BEFORE moving.
            g_plan = compute_gripper_plan(len_x_cm, grip_margin_cm=grip_margin_cm, close_scale=close_scale)
            print(
                f"   gripper plan: len_x={g_plan['len_x_cm']:.2f} cm, "
                f"shrink={g_plan['shrink_cm']:.2f} cm, "
                f"target_open={g_plan['target_open_cm']:.2f} cm "
                f"(open_rad={g_plan['open_rad']:.3f}, target_rad={g_plan['target_rad']:.3f})",
                flush=True,
            )

            # Plan and validate arm trajectory.
            start_q = HOME_Q if arm is None else arm.cur
            traj = plan_pick_place_trajectory(
                part_cm=part_xy,
                box_cm=box_xy,
                z_table_cm=calib.z_table_cm,
                start_q=start_q,
                grasp_z_offset_cm=grasp_z_offset_cm,
                above_z_offset_cm=above_z_offset_cm,
                lift_z_offset_cm=lift_z_offset_cm,
                box_above_z_offset_cm=box_above_z_offset_cm,
                drop_z_offset_cm=drop_z_offset_cm,
            )
            print(
                f"   trajectory: J6={traj['j6_rad']:+.3f} rad, "
                f"X-align={traj['x_alignment']:.4f}, ok={traj['ok']}",
                flush=True,
            )
            for chk in traj["checks"]:
                status = "OK" if chk["ok"] else f"BLOCKED ({chk['reason']})"
                print(
                    f"     - {chk['name']:10s} tip={chk['tip_cm']} cm  "
                    f"cl={chk['clearance_cm']:+.1f} cm  tqe={chk['torque_ratio']:.2f}  [{status}]",
                    flush=True,
                )

            item_record: Dict[str, Any] = {
                "part_id": pid,
                "box_id": bid,
                "gripper_plan": g_plan,
                "trajectory_ok": traj["ok"],
                "j6_rad": traj["j6_rad"],
                "x_alignment": traj["x_alignment"],
                "checks": traj["checks"],
            }

            if not traj["ok"]:
                all_ok = False
                executed.append(item_record)
                live["stage"] = "error"
                live["error"] = f"Trajectory safety check failed for part #{pid}"
                _emit_state(state_file, live)
                print(f"   ABORT: trajectory for part #{pid} failed safety validation", flush=True)
                break

            max_tqe = max((float(c["torque_ratio"]) for c in traj["checks"]), default=0.5)
            chk_tips = {c["name"]: c["tip_cm"] for c in traj["checks"]}
            live.update(
                {
                    "stage": "planning",
                    "active_part_id": pid,
                    "active_box_id": bid,
                    "len_x_cm": round(g_plan["len_x_cm"], 2),
                    "shrink_cm": round(g_plan["shrink_cm"], 2),
                    "target_open_cm": round(g_plan["target_open_cm"], 2),
                    "x_alignment": round(float(traj["x_alignment"]), 4),
                    "torque_ratio": round(max_tqe, 2),
                }
            )
            _emit_state(state_file, live)

            # 6) Execute pick-and-place on hardware (or skip in dry-run).
            if dry_run:
                print(f"   [dry-run] plan valid for part #{pid} -> box #{bid}; no motion sent.", flush=True)
                live["completed_parts"].append(pid)
                live["bin_counts"][str(bid)] = live["bin_counts"].get(str(bid), 0) + 1
                _emit_state(state_file, live)
                executed.append(item_record)
                continue

            assert arm is not None and arm.gripper is not None
            wp = traj["waypoints"]

            open_res = arm.gripper.open()
            print(f"   gripper opened: {open_res['width_cm']:.2f} cm ({open_res['pos_rad']:.3f} rad)", flush=True)
            live["stage"] = "picking"
            live["gripper_width_cm"] = round(float(open_res["width_cm"]), 2)
            live["tip_cm"] = chk_tips.get("grasp", [part_xy[0], part_xy[1], grasp_z_offset_cm])
            _emit_state(state_file, live)

            if "via_to_above_part" in wp:
                arm.move_joints(wp["via_to_above_part"], speed=speed)
            arm.move_joints(wp["above_part"], speed=speed)
            arm.move_joints(wp["grasp"], speed=min(speed, 0.15))

            live["stage"] = "gripping"
            _emit_state(state_file, live)
            close_res = arm.gripper.close_to_plan(g_plan, torque_cap=squeeze_cap, hold_cap=hold_cap)
            print(
                f"   gripper closed: {close_res['width_cm']:.2f} cm ({close_res['pos_rad']:.3f} rad, "
                f"stalled={close_res['stalled']}, reached={close_res['reached']})",
                flush=True,
            )
            live["gripper_width_cm"] = round(float(close_res["width_cm"]), 2)
            _emit_state(state_file, live)
            if keyframes_dir:
                try:
                    os.makedirs(keyframes_dir, exist_ok=True)
                    kf_path = os.path.join(keyframes_dir, f"p{pid}_grasp.jpg")
                    grab_frame(kf_path, cam_ip=cam_ip, timeout=25.0)
                    print(f"   keyframe saved: {kf_path}", flush=True)
                except Exception as kf_err:
                    print(f"   [warn] keyframe grasp snap failed: {kf_err}", flush=True)

            live["stage"] = "moving_to_box"
            live["tip_cm"] = chk_tips.get("drop", [box_xy[0], box_xy[1], drop_z_offset_cm])
            _emit_state(state_file, live)
            arm.move_joints(wp["lift"], speed=min(speed, 0.2))
            if "via_to_above_box" in wp:
                arm.move_joints(wp["via_to_above_box"], speed=speed)
            arm.move_joints(wp["above_box"], speed=speed)
            arm.move_joints(wp["drop"], speed=min(speed, 0.2))
            if keyframes_dir:
                try:
                    os.makedirs(keyframes_dir, exist_ok=True)
                    kf_path = os.path.join(keyframes_dir, f"p{pid}_drop.jpg")
                    grab_frame(kf_path, cam_ip=cam_ip, timeout=25.0)
                    print(f"   keyframe saved: {kf_path}", flush=True)
                except Exception as kf_err:
                    print(f"   [warn] keyframe drop snap failed: {kf_err}", flush=True)

            live["stage"] = "dropping"
            _emit_state(state_file, live)
            rel_res = arm.gripper.open()
            print(f"   released over box #{bid}: {rel_res['width_cm']:.2f} cm", flush=True)
            live["gripper_width_cm"] = round(float(rel_res["width_cm"]), 2)
            live["completed_parts"].append(pid)
            live["bin_counts"][str(bid)] = live["bin_counts"].get(str(bid), 0) + 1
            _emit_state(state_file, live)

            arm.move_joints(wp["above_box"], speed=speed)
            if "via_to_home" in wp:
                arm.move_joints(wp["via_to_home"], speed=speed)
            arm.home(speed=speed)
            live["stage"] = "homed"
            live["tip_cm"] = chk_tips.get("home", [17.4, 0.0, 53.3])
            _emit_state(state_file, live)
            print(f"   returned to HOME_Q after part #{pid}", flush=True)

            item_record["gripper_close"] = close_res
            executed.append(item_record)

        if arm is not None:
            if safe_rest_on_exit:
                live["stage"] = "safe_resting"
                _emit_state(state_file, live)
                print("7) Safe fold to REST_Q and soft release", flush=True)
                arm.safe_fold_and_release()
                live["stage"] = "safe_rested"
                live["tip_cm"] = [11.2, 0.0, 6.0]
                live["torque_ratio"] = 0.0
                _emit_state(state_file, live)
            else:
                # Re-assert holding command at HOME_Q (robot handle is pinned so ~Robot()
                # will NOT cut motor power on exit).
                arm.command(arm.cur + arm.bias)
                live["stage"] = "done"
                _emit_state(state_file, live)
        else:
            live["stage"] = "done"
            _emit_state(state_file, live)
    except KeyboardInterrupt:
        if arm is not None:
            arm.hold_here()
        print("Interrupted: holding arm at current pose (motors stay locked).", flush=True)
        if not dry_run:
            sys.stdout.flush()
            os._exit(4)
        raise
    except Exception as exc:
        live["stage"] = "error"
        live["error"] = str(exc)
        _emit_state(state_file, live)
        if arm is not None:
            try:
                arm.hold_here()
                print("ERROR: holding arm safely at current pose (not dropping).", flush=True)
            except Exception:
                pass
        raise

    return {
        "dry_run": dry_run,
        "scene": scene,
        "executed": executed,
        "ok": all_ok,
    }


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Run full Panthera-HT + PineaCAM pick-and-place work cycle."
    )
    ap.add_argument("--dry-run", action="store_true", help="Plan and validate without moving hardware")
    ap.add_argument("--img", help="Offline image path (skip PineaCAM grab_frame)")
    ap.add_argument("--calib", default=str(DEFAULT_CALIB_PATH), help="Path to calib.json")
    ap.add_argument("--debug-out", help="Optional path to save annotated debug image")
    ap.add_argument("--part-id", type=int, help="Process only the specified 1-based part ID")
    ap.add_argument("--all", action="store_true", help="Process all assigned parts sequentially")
    ap.add_argument(
        "--grip-margin",
        type=float,
        default=DEFAULT_GRIP_MARGIN_CM,
        help="Extra inward grip margin in cm (default: 1.3)",
    )
    ap.add_argument("--cam-ip", default=DEFAULT_CAM_IP, help="PineaCAM IP address")
    ap.add_argument("--speed", type=float, default=0.3, help="Arm joint speed in rad/s (default: 0.3)")
    ap.add_argument("--grasp-z", type=float, default=1.8, help="Grasp height above table in cm")
    ap.add_argument("--above-z", type=float, default=12.0, help="Hover height above part in cm")
    ap.add_argument("--lift-z", type=float, default=18.0, help="Lift height above part in cm")
    ap.add_argument("--box-above-z", type=float, default=20.0, help="Approach height above box in cm")
    ap.add_argument("--drop-z", type=float, default=16.0, help="Release height above box in cm")
    ap.add_argument("--squeeze", type=float, default=0.45, help="Gripper closing torque cap (N*m)")
    ap.add_argument("--hold", type=float, default=0.35, help="Gripper carry hold torque cap (N*m)")
    ap.add_argument(
        "--offset-xy",
        default="0,0",
        help="Optional XY offset dx,dy in cm added to target part coords (e.g. 0,2.5 for forward reach)",
    )
    ap.add_argument(
        "--keyframes-dir",
        help="Optional directory to save PineaCAM keyframe snapshots at grasp and drop",
    )
    ap.add_argument(
        "--close-scale",
        type=float,
        default=0.5,
        help="Multiplier on final gripper target opening width (default: 0.5)",
    )
    ap.add_argument(
        "--work-roi",
        help="Optional desk working ROI in image pixels formatted as x0,y0,w,h",
    )
    ap.add_argument(
        "--work-area-cm",
        help="Optional physical workspace bounds xmin,xmax,ymin,ymax (cm), auto-projected into pixel ROI",
    )
    ap.add_argument(
        "--sort-by",
        choices=("auto", "px", "arm"),
        default="auto",
        help="Numbering order: 'auto' uses arm-base coords for homography and pixel coords for linear",
    )
    ap.add_argument(
        "--min-box-area-cm2",
        type=float,
        help="Optional minimum physical box area in cm^2 (rejects small clutter/desk holes)",
    )
    ap.add_argument(
        "--rest",
        action="store_true",
        help="After completing the cycle, slowly fold to REST_Q and softly release motors (safe_rest)",
    )
    ap.add_argument(
        "--state-file",
        help="Optional JSON file path updated atomically at each stage for live UI sync",
    )
    return ap


def main(argv: Optional[List[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    work_roi = parse_work_roi(args.work_roi)
    work_area_cm = parse_work_area_cm(args.work_area_cm)
    try:
        result = run_cycle(
            calib_path=args.calib,
            img_path=args.img,
            cam_ip=args.cam_ip,
            debug_out=args.debug_out,
            part_id=args.part_id,
            process_all=args.all,
            grip_margin_cm=args.grip_margin,
            dry_run=args.dry_run,
            speed=args.speed,
            grasp_z_offset_cm=args.grasp_z,
            above_z_offset_cm=args.above_z,
            lift_z_offset_cm=args.lift_z,
            box_above_z_offset_cm=args.box_above_z,
            drop_z_offset_cm=args.drop_z,
            squeeze_cap=args.squeeze,
            hold_cap=args.hold,
            work_roi=work_roi,
            work_area_cm=work_area_cm,
            sort_by=args.sort_by,
            min_box_area_cm2=args.min_box_area_cm2,
            safe_rest_on_exit=args.rest,
            offset_xy_cm=tuple(float(v.strip()) for v in args.offset_xy.split(",")),
            keyframes_dir=args.keyframes_dir,
            state_file=args.state_file,
            close_scale=args.close_scale,
        )
    except Exception:
        import traceback

        traceback.print_exc()
        if not args.dry_run:
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(1)
        raise
    rc = 0 if result["ok"] else 3
    if not args.dry_run:
        # Panthera-HT SDK C++ CAN threads hang on normal interpreter exit, and
        # os._exit avoids ~Robot() calling motor stop while the arm is holding at HOME_Q.
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(rc)
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
