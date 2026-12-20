"""Gripper width math and Panthera-HT J7 controller (CAN ID 7).

Max jaw opening is 8.0 cm, linearly mapped to the calibrated motor stroke in
`edge/panthera/gripper.json` (`stall_minus` ~= 0.0 rad -> 0.0 cm closed,
`stall_plus` ~= 1.9735 rad -> 8.0 cm fully open).

Before moving to grasp a part of X-span `len_x_cm`, call `compute_gripper_plan`
to pre-compute the contraction distance:
    shrink_cm = clamp(max_open_cm - len_x_cm, 0.0, max_open_cm)
    target_open_cm = clamp(max_open_cm - shrink_cm - grip_margin_cm, 0.0, max_open_cm)
"""
from __future__ import annotations

import json
import os
import time
from typing import Any, Callable, Dict, Optional, Tuple

_HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIB_PATH = os.path.normpath(os.path.join(_HERE, "..", "panthera", "gripper.json"))
DEFAULT_MAX_OPEN_CM = 8.0
DEFAULT_GRIP_MARGIN_CM = 1.3
DEFAULT_STALL_MINUS_RAD = -0.0094
DEFAULT_STALL_PLUS_RAD = 1.9735


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def load_gripper_calib(calib_path: Optional[str] = None) -> Dict[str, float]:
    """Load `stall_minus` and `stall_plus` (rad) from `gripper.json`."""
    path = calib_path or DEFAULT_CALIB_PATH
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        stall_minus = float(data.get("stall_minus", DEFAULT_STALL_MINUS_RAD))
        stall_plus = float(data.get("stall_plus", DEFAULT_STALL_PLUS_RAD))
    else:
        stall_minus = DEFAULT_STALL_MINUS_RAD
        stall_plus = DEFAULT_STALL_PLUS_RAD
    if stall_plus <= stall_minus:
        raise ValueError(f"Invalid gripper calibration: stall_plus ({stall_plus}) <= stall_minus ({stall_minus})")
    return {
        "stall_minus": stall_minus,
        "stall_plus": stall_plus,
        "travel": stall_plus - stall_minus,
    }


def width_cm_to_rad(
    cm: float,
    max_open_cm: float = DEFAULT_MAX_OPEN_CM,
    calib_path: Optional[str] = None,
) -> float:
    """Convert desired jaw opening width in cm [0, max_open_cm] to J7 motor radians."""
    if max_open_cm <= 0:
        raise ValueError(f"max_open_cm must be positive, got {max_open_cm}")
    cal = load_gripper_calib(calib_path)
    clamped_cm = _clamp(cm, 0.0, max_open_cm)
    frac = clamped_cm / float(max_open_cm)
    return cal["stall_minus"] + frac * (cal["stall_plus"] - cal["stall_minus"])


def rad_to_width_cm(
    rad: float,
    max_open_cm: float = DEFAULT_MAX_OPEN_CM,
    calib_path: Optional[str] = None,
) -> float:
    """Convert J7 motor radians to jaw opening width in cm [0, max_open_cm]."""
    if max_open_cm <= 0:
        raise ValueError(f"max_open_cm must be positive, got {max_open_cm}")
    cal = load_gripper_calib(calib_path)
    frac = (float(rad) - cal["stall_minus"]) / (cal["stall_plus"] - cal["stall_minus"])
    return _clamp(frac * float(max_open_cm), 0.0, max_open_cm)


def compute_gripper_plan(
    len_x_cm: float,
    grip_margin_cm: float = DEFAULT_GRIP_MARGIN_CM,
    max_open_cm: float = DEFAULT_MAX_OPEN_CM,
    calib_path: Optional[str] = None,
    close_scale: float = 1.0,
) -> Dict[str, float]:
    """Pre-compute gripper contraction distance and motor targets before arm motion.

    Parameters
    ----------
    len_x_cm:
        Part width along the arm base X axis (cm).
    grip_margin_cm:
        Extra inward squeeze margin (cm) so jaws grip firmly without crushing.
    max_open_cm:
        Maximum jaw opening width (cm), default 8.0.
    calib_path:
        Optional path to `gripper.json`.
    close_scale:
        Scale factor applied to final target opening width (e.g. 0.5 for tighter grip).

    Returns
    -------
    dict with keys: `len_x_cm`, `shrink_cm`, `target_open_cm`, `open_rad`, `target_rad`.
    """
    len_x = float(len_x_cm)
    max_open = float(max_open_cm)
    margin = float(grip_margin_cm)
    scale = max(0.0, float(close_scale))

    shrink_cm = _clamp(max_open - len_x, 0.0, max_open)
    target_open_cm = _clamp((max_open - shrink_cm - margin) * scale, 0.0, max_open)
    open_rad = width_cm_to_rad(max_open, max_open_cm=max_open, calib_path=calib_path)
    target_rad = width_cm_to_rad(target_open_cm, max_open_cm=max_open, calib_path=calib_path)

    return {
        "len_x_cm": len_x,
        "shrink_cm": shrink_cm,
        "target_open_cm": target_open_cm,
        "open_rad": open_rad,
        "target_rad": target_rad,
    }


class GripperController:
    """Hardware controller for Panthera-HT gripper motor (CAN ID 7)."""

    def __init__(
        self,
        robot: Any,
        motor: Any,
        arm_hold_fn: Optional[Callable[[], None]] = None,
        calib_path: Optional[str] = None,
        max_open_cm: float = DEFAULT_MAX_OPEN_CM,
    ) -> None:
        self.robot = robot
        self.motor = motor
        self.arm_hold_fn = arm_hold_fn
        self.calib_path = calib_path
        self.max_open_cm = float(max_open_cm)
        self.calib = load_gripper_calib(calib_path)

        pos, _ = self.read_state()
        self.cmd_rad: float = pos
        self.cmd_cap: float = 0.5
        self.cmd_vel: float = 0.8

    def read_state(self) -> Tuple[float, float]:
        """Read current J7 (position_rad, torque_nm) with Panthera stale-read sleep."""
        time.sleep(0.03)
        self.robot.send_get_motor_state_cmd()
        self.robot.motor_send_cmd()
        time.sleep(0.03)
        st = self.motor.get_current_motor_state()
        return float(st.position), float(st.torque)

    def _send_command(self, target_rad: float, torque_cap: float, velocity: float = 0.8) -> None:
        self.cmd_rad = float(target_rad)
        self.cmd_cap = float(torque_cap)
        self.cmd_vel = float(velocity)
        if self.arm_hold_fn is not None:
            self.arm_hold_fn()
        self.motor.pos_vel_MAXtqe(self.cmd_rad, self.cmd_vel, self.cmd_cap)
        self.robot.motor_send_cmd()

    def move_to(
        self,
        target_rad: float,
        torque_cap: float = 0.5,
        velocity: float = 0.8,
        wait: float = 3.5,
        tol: float = 0.04,
    ) -> Dict[str, Any]:
        """Drive J7 toward `target_rad` until reached, stalled, or timeout."""
        t0 = time.time()
        hist = []
        reached = False
        stalled = False
        pos, torque = self.read_state()

        while time.time() - t0 < wait:
            self._send_command(target_rad, torque_cap, velocity=velocity)
            pos, torque = self.read_state()
            now = time.time()
            hist.append((now, pos))

            if abs(pos - target_rad) < tol:
                reached = True
                break

            recent = [x for t_, x in hist if t_ > now - 0.6]
            if now - t0 > 1.5 and len(recent) > 4 and (max(recent) - min(recent)) < 0.004:
                stalled = True
                break

        if not reached and abs(pos - target_rad) < tol:
            reached = True

        return {
            "pos_rad": pos,
            "width_cm": rad_to_width_cm(pos, max_open_cm=self.max_open_cm, calib_path=self.calib_path),
            "torque": torque,
            "reached": reached,
            "stalled": stalled,
        }

    def open(
        self,
        open_cm: Optional[float] = None,
        torque_cap: float = 0.5,
        wait: float = 3.5,
    ) -> Dict[str, Any]:
        """Open jaws to `open_cm` (default `max_open_cm` = 8.0 cm)."""
        width = self.max_open_cm if open_cm is None else float(open_cm)
        target_rad = width_cm_to_rad(width, max_open_cm=self.max_open_cm, calib_path=self.calib_path)
        return self.move_to(target_rad, torque_cap=torque_cap, wait=wait)

    def close_to_plan(
        self,
        plan: Dict[str, float],
        torque_cap: float = 0.45,
        hold_cap: float = 0.35,
        wait: float = 4.0,
    ) -> Dict[str, Any]:
        """Close jaws to pre-computed plan target with gentle torque, then hold gently."""
        target_rad = float(plan["target_rad"])
        res = self.move_to(target_rad, torque_cap=torque_cap, wait=wait)

        # Hold gently at contact position so we don't keep crushing the part during lift/carry.
        hold_rad = max(self.calib["stall_minus"], res["pos_rad"] - 0.02)
        self._send_command(hold_rad, hold_cap)

        res["plan"] = dict(plan)
        res["hold_rad"] = hold_rad
        res["hold_cap"] = float(hold_cap)
        return res
