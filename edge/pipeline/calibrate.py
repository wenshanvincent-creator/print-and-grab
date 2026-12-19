"""Orthographic pixel <-> arm-base XY linear calibration for Panthera-HT.

Because the overhead PineaCAM photo is orthographic (正投影), with image horizontal
axis `u` parallel to the arm-base X axis and image vertical axis `v` parallel to
the arm-base Y axis, the coordinate transform is linear with correction constants:

    x_cm = sx_cm_per_px * u + c_x_cm   (equivalently sx * (u - u0) + x0_cm)
    y_cm = sy_cm_per_px * v + c_y_cm   (equivalently sy * (v - v0) + y0_cm)

Supports single-point calibration (with known cm/px or known-size marker) and
two-point calibration, both online (reading joints q1..q6 via Panthera SDK + FK)
and offline (via --arm-cm / --px / --img).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Sequence

DEFAULT_CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib.json")


@dataclass
class Calibration:
    """Linear orthographic calibration between image pixels (u, v) and arm-base (x_cm, y_cm)."""

    u0: float
    v0: float
    x0_cm: float
    y0_cm: float
    sx_cm_per_px: float
    sy_cm_per_px: float
    c_x_cm: float
    c_y_cm: float
    z_table_cm: float

    def __post_init__(self) -> None:
        self.u0 = float(self.u0)
        self.v0 = float(self.v0)
        self.x0_cm = float(self.x0_cm)
        self.y0_cm = float(self.y0_cm)
        self.sx_cm_per_px = float(self.sx_cm_per_px)
        self.sy_cm_per_px = float(self.sy_cm_per_px)
        self.c_x_cm = float(self.c_x_cm)
        self.c_y_cm = float(self.c_y_cm)
        self.z_table_cm = float(self.z_table_cm)
        if self.sx_cm_per_px == 0.0 or self.sy_cm_per_px == 0.0:
            raise ValueError("sx_cm_per_px and sy_cm_per_px must be non-zero")

    @classmethod
    def from_single_point(
        cls,
        u0: float,
        v0: float,
        x0_cm: float,
        y0_cm: float,
        z_table_cm: float,
        *,
        cm_per_px: float | tuple[float, float] | None = None,
        sx_cm_per_px: float | None = None,
        sy_cm_per_px: float | None = None,
        flip_x: bool = False,
        flip_y: bool = True,
    ) -> "Calibration":
        """Build linear calibration from 1 reference point and pixel scale.

        By default `flip_y=True` because image `v` increases downward while arm Y
        increases upward/forward in the overhead view.
        """
        if sx_cm_per_px is None or sy_cm_per_px is None:
            if cm_per_px is None:
                raise ValueError("Provide either cm_per_px or both sx_cm_per_px and sy_cm_per_px")
            if isinstance(cm_per_px, (tuple, list)):
                if len(cm_per_px) != 2:
                    raise ValueError("cm_per_px tuple must have length 2")
                sx_mag, sy_mag = abs(float(cm_per_px[0])), abs(float(cm_per_px[1]))
            else:
                sx_mag = sy_mag = abs(float(cm_per_px))
            sx = -sx_mag if flip_x else sx_mag
            sy = -sy_mag if flip_y else sy_mag
        else:
            sx = float(sx_cm_per_px)
            sy = float(sy_cm_per_px)

        u0_f, v0_f = float(u0), float(v0)
        x0_f, y0_f = float(x0_cm), float(y0_cm)
        c_x = x0_f - sx * u0_f
        c_y = y0_f - sy * v0_f
        return cls(
            u0=u0_f,
            v0=v0_f,
            x0_cm=x0_f,
            y0_cm=y0_f,
            sx_cm_per_px=sx,
            sy_cm_per_px=sy,
            c_x_cm=c_x,
            c_y_cm=c_y,
            z_table_cm=float(z_table_cm),
        )

    @classmethod
    def from_two_points(
        cls,
        p1_px: Sequence[float],
        p1_arm_cm: Sequence[float],
        p2_px: Sequence[float],
        p2_arm_cm: Sequence[float],
        *,
        z_table_cm: float | None = None,
    ) -> "Calibration":
        """Solve sx, sy, c_x, c_y, z_table_cm directly from two calibration points."""
        u1, v1 = float(p1_px[0]), float(p1_px[1])
        u2, v2 = float(p2_px[0]), float(p2_px[1])
        x1, y1 = float(p1_arm_cm[0]), float(p1_arm_cm[1])
        x2, y2 = float(p2_arm_cm[0]), float(p2_arm_cm[1])

        du = u2 - u1
        dv = v2 - v1
        if abs(du) < 1e-6 or abs(dv) < 1e-6:
            raise ValueError(
                f"Two calibration points must differ in both u and v (du={du}, dv={dv})"
            )

        sx = (x2 - x1) / du
        sy = (y2 - y1) / dv
        c_x = x1 - sx * u1
        c_y = y1 - sy * v1

        if z_table_cm is not None:
            z_tab = float(z_table_cm)
        elif len(p1_arm_cm) >= 3 and len(p2_arm_cm) >= 3:
            z_tab = 0.5 * (float(p1_arm_cm[2]) + float(p2_arm_cm[2]))
        elif len(p1_arm_cm) >= 3:
            z_tab = float(p1_arm_cm[2])
        elif len(p2_arm_cm) >= 3:
            z_tab = float(p2_arm_cm[2])
        else:
            z_tab = 0.0

        return cls(
            u0=u1,
            v0=v1,
            x0_cm=x1,
            y0_cm=y1,
            sx_cm_per_px=sx,
            sy_cm_per_px=sy,
            c_x_cm=c_x,
            c_y_cm=c_y,
            z_table_cm=z_tab,
        )

    def px_to_arm_cm(self, u: float, v: float) -> tuple[float, float]:
        """Map image pixel (u, v) to arm-base (x_cm, y_cm)."""
        x_cm = self.sx_cm_per_px * float(u) + self.c_x_cm
        y_cm = self.sy_cm_per_px * float(v) + self.c_y_cm
        return (x_cm, y_cm)

    def arm_cm_to_px(self, x_cm: float, y_cm: float) -> tuple[float, float]:
        """Inverse map from arm-base (x_cm, y_cm) to image pixel (u, v)."""
        u = (float(x_cm) - self.c_x_cm) / self.sx_cm_per_px
        v = (float(y_cm) - self.c_y_cm) / self.sy_cm_per_px
        return (u, v)

    def px_size_to_cm(self, w_px: float, h_px: float) -> tuple[float, float]:
        """Convert axis-aligned pixel extents (w_px, h_px) to physical (len_x_cm, len_y_cm)."""
        return (
            abs(self.sx_cm_per_px) * float(w_px),
            abs(self.sy_cm_per_px) * float(h_px),
        )

    def to_dict(self) -> dict[str, float]:
        return asdict(self)

    def save(self, path: str | os.PathLike[str] = DEFAULT_CALIB_PATH) -> str:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)
            f.write("\n")
        return str(p)

    @classmethod
    def load(cls, path: str | os.PathLike[str] = DEFAULT_CALIB_PATH) -> "Calibration":
        p = Path(path)
        with p.open("r", encoding="utf-8") as f:
            data = json.load(f)

        sx = float(data["sx_cm_per_px"])
        sy = float(data["sy_cm_per_px"])
        z_table = float(data.get("z_table_cm", 0.0))

        if "c_x_cm" in data:
            c_x = float(data["c_x_cm"])
            u0 = float(data.get("u0", 0.0))
            x0 = float(data.get("x0_cm", sx * u0 + c_x))
        else:
            u0 = float(data["u0"])
            x0 = float(data["x0_cm"])
            c_x = x0 - sx * u0

        if "c_y_cm" in data:
            c_y = float(data["c_y_cm"])
            v0 = float(data.get("v0", 0.0))
            y0 = float(data.get("y0_cm", sy * v0 + c_y))
        else:
            v0 = float(data["v0"])
            y0 = float(data["y0_cm"])
            c_y = y0 - sy * v0

        return cls(
            u0=u0,
            v0=v0,
            x0_cm=x0,
            y0_cm=y0,
            sx_cm_per_px=sx,
            sy_cm_per_px=sy,
            c_x_cm=c_x,
            c_y_cm=c_y,
            z_table_cm=z_table,
        )


def joints_to_tip_cm(q: Sequence[float]) -> tuple[float, float, float]:
    """Compute arm gripper tip (x_cm, y_cm, z_cm) from joint angles q1..q6 (rad)."""
    if len(q) != 6:
        raise ValueError(f"Expected 6 joint angles, got {len(q)}")
    from edge.panthera.kinematics import fk

    pos_m, _ = fk([float(v) for v in q])
    return (float(pos_m[0]) * 100.0, float(pos_m[1]) * 100.0, float(pos_m[2]) * 100.0)


def read_arm_tip_cm(samples: int = 5) -> tuple[float, float, float]:
    """Read current Panthera-HT joints q1..q6 via SDK and return tip (x_cm, y_cm, z_cm)."""
    from edge.panthera.arm_common import open_robot

    robot, motors = open_robot([1, 2, 3, 4, 5, 6])
    for _ in range(max(1, samples)):
        robot.send_get_motor_state_cmd()
        time.sleep(0.03)
    q = [float(motors[i].get_current_motor_state().position) for i in range(1, 7)]
    return joints_to_tip_cm(q)


def detect_calibration_marker(
    img,
    *,
    sat_min: int = 80,
    val_min: int = 80,
    min_area_px: float = 100.0,
) -> tuple[float, float, float, float]:
    """Locate a calibration marker blob in an overhead BGR image.

    Returns:
        (u, v, w_px, h_px): marker centroid and axis-aligned pixel width/height.
    """
    import cv2
    import numpy as np

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 1] >= sat_min) & (hsv[..., 2] >= val_min)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area_px]
    if not cnts:
        # Fallback: bright blob against dark background
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        cnts, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cnts = [c for c in cnts if cv2.contourArea(c) >= min_area_px]

    if not cnts:
        raise RuntimeError("No calibration marker found in image")

    best = max(cnts, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(best)
    M = cv2.moments(best)
    if M["m00"] > 0:
        u = M["m10"] / M["m00"]
        v = M["m01"] / M["m00"]
    else:
        u = x + 0.5 * w
        v = y + 0.5 * h
    return (float(u), float(v), float(w), float(h))


def _parse_floats(text: str, count: int, name: str) -> tuple[float, ...]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != count:
        raise ValueError(f"{name} expects {count} comma-separated numbers, got: {text!r}")
    return tuple(float(p) for p in parts)


def _load_or_grab_image(img_path: str | None, cam_ip: str):
    from .camera import grab_frame, load_frame

    if img_path:
        return load_frame(img_path)
    tmp = os.path.join(tempfile.gettempdir(), f"hackflows_calib_{int(time.time())}.jpg")
    saved = grab_frame(tmp, cam_ip=cam_ip)
    return load_frame(saved)


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Orthographic pixel <-> arm-base XY linear calibration."
    )
    ap.add_argument(
        "--mode",
        choices=("single", "two-point"),
        default="single",
        help="Calibration mode: single point + scale, or two points.",
    )
    ap.add_argument("--out", default=DEFAULT_CALIB_PATH, help="Output calib.json path")
    ap.add_argument("--cam-ip", default="10.30.246.196", help="PineaCAM IP address")
    ap.add_argument("--img", help="Offline image path (used when --px is omitted or --marker-cm is used)")

    # Single-point options
    ap.add_argument("--arm-cm", help="Offline arm tip coordinate x,y,z in cm")
    ap.add_argument("--px", help="Calibration point pixel u,v")
    ap.add_argument("--cm-per-px", type=float, help="Known isotropic scale in cm/px")
    ap.add_argument("--marker-cm", help="Known marker physical size W,H in cm")
    ap.add_argument("--marker-px", help="Known marker pixel size W,H (offline alternative to --img)")
    ap.add_argument("--flip-x", action="store_true", default=False, help="Negate sx (image u opposite arm X)")
    ap.add_argument(
        "--flip-y",
        dest="flip_y",
        action="store_true",
        default=True,
        help="Negate sy (default: True, since image v grows downward)",
    )
    ap.add_argument(
        "--no-flip-y",
        dest="flip_y",
        action="store_false",
        help="Keep sy positive (image v same direction as arm Y)",
    )

    # Two-point options
    ap.add_argument("--arm-cm1", help="Point 1 arm tip x,y,z in cm")
    ap.add_argument("--arm-cm2", help="Point 2 arm tip x,y,z in cm")
    ap.add_argument("--px1", help="Point 1 image pixel u,v")
    ap.add_argument("--px2", help="Point 2 image pixel u,v")
    ap.add_argument("--img1", help="Point 1 offline image path")
    ap.add_argument("--img2", help="Point 2 offline image path")
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = build_arg_parser()
    args = ap.parse_args(argv)
    used_hardware = False

    if args.mode == "single":
        if args.arm_cm:
            x0, y0, z0 = _parse_floats(args.arm_cm, 3, "--arm-cm")
        else:
            print("Place arm tip on the calibration point, then press Enter...", flush=True)
            input()
            x0, y0, z0 = read_arm_tip_cm()
            used_hardware = True
            print(f"Read arm tip: ({x0:.2f}, {y0:.2f}, {z0:.2f}) cm", flush=True)

        marker_wh_px: tuple[float, float] | None = None
        if args.px:
            u0, v0 = _parse_floats(args.px, 2, "--px")
            if args.marker_px:
                marker_wh_px = _parse_floats(args.marker_px, 2, "--marker-px")
            elif args.marker_cm and args.img:
                img = _load_or_grab_image(args.img, args.cam_ip)
                _, _, mw, mh = detect_calibration_marker(img)
                marker_wh_px = (mw, mh)
        else:
            img = _load_or_grab_image(args.img, args.cam_ip)
            u0, v0, mw, mh = detect_calibration_marker(img)
            marker_wh_px = (mw, mh)
            print(f"Detected marker at px=({u0:.1f}, {v0:.1f}), size=({mw:.1f}, {mh:.1f}) px", flush=True)

        if args.cm_per_px is not None:
            cm_per_px: float | tuple[float, float] = args.cm_per_px
        elif args.marker_cm is not None:
            mw_cm, mh_cm = _parse_floats(args.marker_cm, 2, "--marker-cm")
            if marker_wh_px is None:
                img = _load_or_grab_image(args.img, args.cam_ip)
                _, _, mw, mh = detect_calibration_marker(img)
                marker_wh_px = (mw, mh)
            if marker_wh_px[0] <= 0 or marker_wh_px[1] <= 0:
                raise ValueError("Detected marker size must be positive")
            cm_per_px = (mw_cm / marker_wh_px[0], mh_cm / marker_wh_px[1])
        else:
            ap.error("--mode single requires either --cm-per-px or --marker-cm")

        calib = Calibration.from_single_point(
            u0=u0,
            v0=v0,
            x0_cm=x0,
            y0_cm=y0,
            z_table_cm=z0,
            cm_per_px=cm_per_px,
            flip_x=args.flip_x,
            flip_y=args.flip_y,
        )
    else:
        if args.arm_cm1:
            p1_arm = _parse_floats(args.arm_cm1, 3, "--arm-cm1")
        else:
            print("Place arm tip on calibration point P1, then press Enter...", flush=True)
            input()
            p1_arm = read_arm_tip_cm()
            used_hardware = True
            print(f"P1 arm tip: ({p1_arm[0]:.2f}, {p1_arm[1]:.2f}, {p1_arm[2]:.2f}) cm", flush=True)

        if args.px1:
            p1_px = _parse_floats(args.px1, 2, "--px1")
        else:
            img1 = _load_or_grab_image(args.img1 or args.img, args.cam_ip)
            u1, v1, _, _ = detect_calibration_marker(img1)
            p1_px = (u1, v1)
            print(f"P1 marker px: ({u1:.1f}, {v1:.1f})", flush=True)

        if args.arm_cm2:
            p2_arm = _parse_floats(args.arm_cm2, 3, "--arm-cm2")
        else:
            print("Place arm tip on calibration point P2, then press Enter...", flush=True)
            input()
            p2_arm = read_arm_tip_cm()
            used_hardware = True
            print(f"P2 arm tip: ({p2_arm[0]:.2f}, {p2_arm[1]:.2f}, {p2_arm[2]:.2f}) cm", flush=True)

        if args.px2:
            p2_px = _parse_floats(args.px2, 2, "--px2")
        else:
            img2 = _load_or_grab_image(args.img2 or args.img, args.cam_ip)
            u2, v2, _, _ = detect_calibration_marker(img2)
            p2_px = (u2, v2)
            print(f"P2 marker px: ({u2:.1f}, {v2:.1f})", flush=True)

        calib = Calibration.from_two_points(p1_px, p1_arm, p2_px, p2_arm)

    saved_path = calib.save(args.out)
    print(f"Saved calibration to {saved_path}:", flush=True)
    print(json.dumps(calib.to_dict(), indent=2), flush=True)
    if used_hardware:
        sys.stdout.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
