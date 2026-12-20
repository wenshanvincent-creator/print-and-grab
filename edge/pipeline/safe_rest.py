"""Safe slow fold-and-release CLI & API for the Panthera-HT arm.

Slowly folds the arm in stages to the URDF zero rest pose (`REST_Q = [0, 0, 0, 0, 0, 0]`)
— keeping the wrist clear of the J1 base motor and table — then softly ramps down holding
torque caps before issuing `stop()` so the arm never slams down on power-off.

CLI usage:
    python -u -m edge.pipeline.safe_rest                  # fold slowly to rest and release motors
    python -u -m edge.pipeline.safe_rest --keep-j1        # fold in place without turning J1
    python -u -m edge.pipeline.safe_rest --speed 0.15     # extra slow fold
    python -u -m edge.pipeline.safe_rest --dry-run        # preview stages without moving arm

Python API usage:
    from edge.pipeline.safe_rest import safe_rest_arm
    safe_rest_arm(speed=0.18)
"""
from __future__ import annotations

import argparse
import os
import sys
from typing import List, Optional, Sequence

import numpy as np

from edge.pipeline.arm import (
    CAPS_ARR,
    HOME_Q,
    ArmController,
    min_clearance_cm,
    plan_safe_fold_waypoints,
)
from edge.panthera.kinematics import fk, gravity_torque


def safe_rest_arm(
    *,
    speed: float = 0.18,
    keep_j1: bool = False,
    j1_target: float = 0.0,
    ramp_duration: float = 1.0,
    release: bool = True,
    include_gripper: bool = True,
    dry_run: bool = False,
    start_q: Optional[Sequence[float]] = None,
) -> np.ndarray:
    """High-level API: connect to Panthera-HT, fold safely to `REST_Q`, and release motors."""
    if dry_run:
        q0 = HOME_Q.copy() if start_q is None else np.asarray(start_q, dtype=float)
        stages = plan_safe_fold_waypoints(q0, keep_j1=keep_j1, j1_target=j1_target)
        print(f"[dry-run] start q={np.round(q0, 3).tolist()}", flush=True)
        prev = q0
        for name, q_stage, spd_scale in stages:
            tip_cm = np.round(fk(q_stage)[0] * 100.0, 1).tolist()
            tqe = float(np.max(np.abs(gravity_torque(q_stage)) / CAPS_ARR))
            cl = min_clearance_cm(prev, q_stage, z_table_cm=0.0)
            print(
                f"  {name:12s} tip={tip_cm} cm  q={np.round(q_stage, 3).tolist()}  "
                f"speed={max(0.05, speed * spd_scale):.2f} rad/s  cl={cl:+.1f} cm  tqe={tqe:.2f}",
                flush=True,
            )
            prev = q_stage
        if release:
            print(f"  [dry-run] soft torque ramp-down ({ramp_duration:.1f}s) -> motor stop", flush=True)
        return prev

    ctrl = ArmController(speed=speed).connect(include_gripper=include_gripper)
    try:
        return ctrl.safe_fold_and_release(
            speed=speed,
            keep_j1=keep_j1,
            j1_target=j1_target,
            ramp_duration=ramp_duration,
            release=release,
        )
    except KeyboardInterrupt:
        print("\nInterrupted! Holding current pose safely (not dropping).", flush=True)
        ctrl.hold_here()
        raise


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Slowly fold the Panthera-HT arm to its rest pose and softly release torque."
    )
    ap.add_argument("--speed", type=float, default=0.18, help="Base joint speed in rad/s (default: 0.18)")
    ap.add_argument("--keep-j1", action="store_true", help="Keep current J1 yaw while folding in place")
    ap.add_argument("--j1", type=float, default=0.0, help="Target J1 yaw in rad when not --keep-j1 (default: 0.0)")
    ap.add_argument("--ramp", type=float, default=1.0, help="Torque ramp-down duration in seconds (default: 1.0)")
    ap.add_argument("--no-release", action="store_true", help="Hold at rest pose instead of releasing motors")
    ap.add_argument("--no-gripper", action="store_true", help="Skip connecting gripper motor ID 7")
    ap.add_argument("--dry-run", action="store_true", help="Print planned fold stages without moving hardware")
    return ap


def main(argv: Optional[List[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        safe_rest_arm(
            speed=args.speed,
            keep_j1=args.keep_j1,
            j1_target=args.j1,
            ramp_duration=args.ramp,
            release=not args.no_release,
            include_gripper=not args.no_gripper,
            dry_run=args.dry_run,
        )
    except KeyboardInterrupt:
        if not args.dry_run:
            sys.stdout.flush()
            os._exit(130)
        return 130

    print("DONE: arm safely folded" + (" and motors released (safe to power off)." if not args.no_release else " and holding."), flush=True)
    if not args.dry_run:
        sys.stdout.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
