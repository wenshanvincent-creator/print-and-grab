"""Pixel <-> arm-base XY calibration for Panthera-HT + PineaCAM.

Supports two coordinate models:
  1. ``linear`` (orthographic axis-aligned):
         x_cm = sx_cm_per_px * u + c_x_cm
         y_cm = sy_cm_per_px * v + c_y_cm
     Built via ``--mode single`` or ``--mode two-point``.
  2. ``homography`` (4-point projective transform, Plan B):
         [x_cm, y_cm, 1]^T ~ H_px_to_arm @ [u, v, 1]^T
     Handles arbitrary camera placement (opposite table / 180 deg, 90 deg, tilted
     or angled overhead views) without distortion. Built via ``--mode four-point``
     or updated touch-free from a single photo via ``--mode reproject``.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

DEFAULT_CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib.json")
CORNER_ORDER = ("BL", "BR", "TR", "TL")

# Mapping from image-space corner order (TL, TR, BR, BL) to physical pad corners
# for each camera rotation around the overhead normal (degrees clockwise from standard).
_ORIENTATION_TO_PHYSICAL = {
    0: ("TL", "TR", "BR", "BL"),
    90: ("BL", "TL", "TR", "BR"),
    180: ("BR", "BL", "TL", "TR"),
    270: ("TR", "BR", "BL", "TL"),
}


def _normalize_corners(
    corners: Mapping[str, Sequence[float]] | Sequence[Sequence[float]],
) -> dict[str, list[float]]:
    """Normalize 4 corner points into a dict keyed by BL, BR, TR, TL."""
    if isinstance(corners, Mapping):
        out: dict[str, list[float]] = {}
        for k in CORNER_ORDER:
            if k not in corners:
                raise ValueError(f"Missing corner {k!r}; expected keys {CORNER_ORDER}")
            out[k] = [float(v) for v in corners[k]]
        return out
    if len(corners) != 4:
        raise ValueError(f"Expected 4 corners ({CORNER_ORDER}), got {len(corners)}")
    return {k: [float(v) for v in pt] for k, pt in zip(CORNER_ORDER, corners)}


def _regularize_rect_corners(
    arm_map: Mapping[str, Sequence[float]],
) -> dict[str, list[float]]:
    """Project 4 ordered pad corners (BL, BR, TR, TL) onto the closest rigid rectangle.

    Removes small manual-touch non-rectangularity (e.g., 1-2 cm skew on one corner)
    that would otherwise inject spurious projective distortion into an 8-DOF homography
    when extrapolating outside the pad. Already-rectangular inputs are unchanged.
    """
    import math
    import numpy as np

    pts = np.asarray([arm_map[k][:2] for k in CORNER_ORDER], dtype=np.float64)
    center = pts.mean(axis=0)
    p = pts - center  # [BL, BR, TR, TL]

    vx = 0.5 * ((p[1] - p[0]) + (p[2] - p[3]))
    vy = 0.5 * ((p[3] - p[0]) + (p[2] - p[1]))
    w_init = float(np.linalg.norm(vx))
    h_init = float(np.linalg.norm(vy))
    if w_init < 1e-6 or h_init < 1e-6:
        return {k: [float(arm_map[k][0]), float(arm_map[k][1])] for k in CORNER_ORDER}

    # Preserve handedness (det > 0 for standard CCW BL->BR->TR->TL)
    handed = 1.0 if (vx[0] * vy[1] - vx[1] * vy[0]) >= 0.0 else -1.0
    sx_signs = np.array([-1.0, 1.0, 1.0, -1.0], dtype=np.float64)
    sy_signs = np.array([-1.0, -1.0, 1.0, 1.0], dtype=np.float64) * handed

    qx = 0.5 * w_init * sx_signs
    qy = 0.5 * h_init * sy_signs
    c_val = float(np.sum(qx * p[:, 0] + qy * p[:, 1]))
    s_val = float(np.sum(qx * p[:, 1] - qy * p[:, 0]))
    theta = math.atan2(s_val, c_val)

    ex = np.array([math.cos(theta), math.sin(theta)], dtype=np.float64)
    ey = np.array([-math.sin(theta), math.cos(theta)], dtype=np.float64) * handed

    half_w = float(np.sum((p @ ex) * sx_signs) / 4.0)
    half_h = float(np.sum((p @ ey) * (sy_signs * handed)) / 4.0)
    if half_w <= 1e-6 or half_h <= 1e-6:
        return {k: [float(arm_map[k][0]), float(arm_map[k][1])] for k in CORNER_ORDER}

    rect = {
        "BL": (center - half_w * ex - half_h * ey).tolist(),
        "BR": (center + half_w * ex - half_h * ey).tolist(),
        "TR": (center + half_w * ex + half_h * ey).tolist(),
        "TL": (center - half_w * ex + half_h * ey).tolist(),
    }
    return {k: [float(v[0]), float(v[1])] for k, v in rect.items()}


def _compute_homography(src_pts: Sequence[Sequence[float]], dst_pts: Sequence[Sequence[float]]) -> list[list[float]]:
    """Compute 3x3 homography mapping 4 2D source points to 4 2D destination points."""
    import numpy as np

    src = np.asarray(src_pts, dtype=np.float64)
    dst = np.asarray(dst_pts, dtype=np.float64)
    if src.shape != (4, 2) or dst.shape != (4, 2):
        raise ValueError(f"Homography requires 4x2 point arrays, got {src.shape} and {dst.shape}")

    try:
        import cv2

        H = cv2.getPerspectiveTransform(src.astype(np.float32), dst.astype(np.float32)).astype(np.float64)
    except Exception:
        # Pure-NumPy DLT fallback (works even without OpenCV)
        A = []
        for (u, v), (x, y) in zip(src, dst):
            A.append([-u, -v, -1.0, 0.0, 0.0, 0.0, u * x, v * x, x])
            A.append([0.0, 0.0, 0.0, -u, -v, -1.0, u * y, v * y, y])
        _, _, vt = np.linalg.svd(np.asarray(A, dtype=np.float64))
        H = vt[-1].reshape(3, 3)
        if abs(H[2, 2]) > 1e-12:
            H = H / H[2, 2]

    if not np.all(np.isfinite(H)) or abs(np.linalg.det(H)) < 1e-12:
        raise ValueError("Degenerate 4-point correspondence: homography is singular")
    return H.tolist()


def _apply_homography(H: Sequence[Sequence[float]], u: float, v: float) -> tuple[float, float]:
    h00, h01, h02 = H[0]
    h10, h11, h12 = H[1]
    h20, h21, h22 = H[2]
    w = h20 * u + h21 * v + h22
    if abs(w) < 1e-12:
        raise ValueError(f"Homography projection singular at ({u}, {v})")
    return ((h00 * u + h01 * v + h02) / w, (h10 * u + h11 * v + h12) / w)


@dataclass
class Calibration:
    """Pixel (u, v) <-> arm-base (x_cm, y_cm) calibration (linear or 4-point homography)."""

    u0: float
    v0: float
    x0_cm: float
    y0_cm: float
    sx_cm_per_px: float
    sy_cm_per_px: float
    c_x_cm: float
    c_y_cm: float
    z_table_cm: float
    transform: str = "linear"
    H_px_to_arm: list[list[float]] | None = None
    H_arm_to_px: list[list[float]] | None = None
    pad_arm_corners_cm: dict[str, list[float]] | None = None
    pad_px_corners: dict[str, list[float]] | None = None
    work_area_cm: list[float] | None = None
    cam_orientation_deg: int = 0
    parallax_offset_cm: list[float] | None = None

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
        self.transform = str(self.transform or "linear")
        self.cam_orientation_deg = int(self.cam_orientation_deg) % 360

        if self.transform not in ("linear", "homography"):
            raise ValueError(f"Unsupported transform type: {self.transform!r}")

        if self.transform == "linear":
            if self.sx_cm_per_px == 0.0 or self.sy_cm_per_px == 0.0:
                raise ValueError("sx_cm_per_px and sy_cm_per_px must be non-zero")
        else:
            if self.H_px_to_arm is None:
                raise ValueError("homography transform requires H_px_to_arm")
            import numpy as np

            H = np.asarray(self.H_px_to_arm, dtype=np.float64)
            if H.shape != (3, 3):
                raise ValueError(f"H_px_to_arm must be 3x3, got {H.shape}")
            self.H_px_to_arm = H.tolist()
            if self.H_arm_to_px is None:
                self.H_arm_to_px = np.linalg.inv(H).tolist()
            else:
                self.H_arm_to_px = np.asarray(self.H_arm_to_px, dtype=np.float64).tolist()

        if self.work_area_cm is not None:
            if len(self.work_area_cm) != 4:
                raise ValueError("work_area_cm must be [x_min, x_max, y_min, y_max]")
            self.work_area_cm = [float(v) for v in self.work_area_cm]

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
        work_area_cm: Sequence[float] | None = None,
    ) -> "Calibration":
        """Build linear calibration from 1 reference point and pixel scale."""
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
            transform="linear",
            work_area_cm=list(work_area_cm) if work_area_cm is not None else None,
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
        work_area_cm: Sequence[float] | None = None,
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
            transform="linear",
            work_area_cm=list(work_area_cm) if work_area_cm is not None else None,
        )

    @classmethod
    def from_four_points(
        cls,
        px_corners: Mapping[str, Sequence[float]] | Sequence[Sequence[float]],
        arm_corners_cm: Mapping[str, Sequence[float]] | Sequence[Sequence[float]],
        *,
        z_table_cm: float | None = None,
        work_area_cm: Sequence[float] | None = None,
        cam_orientation_deg: int = 0,
        regularize_rect: bool = True,
    ) -> "Calibration":
        """Build 4-point projective (homography) calibration for arbitrary camera view/tilt.

        Accepts either dicts keyed by ``{"BL", "BR", "TR", "TL"}`` or 4-element sequences
        in ``(BL, BR, TR, TL)`` order. Arm corners may be 2D ``[x, y]`` or 3D ``[x, y, z]``.
        When ``regularize_rect=True`` (default), projects ``arm_corners_cm`` onto the
        closest rigid rectangle so small manual-touch skew does not blow up homography
        extrapolation outside the pad.
        """
        import numpy as np

        px_map = _normalize_corners(px_corners)
        arm_map_raw = _normalize_corners(arm_corners_cm)

        if z_table_cm is not None:
            z_tab = float(z_table_cm)
        else:
            zs = [pt[2] for pt in arm_map_raw.values() if len(pt) >= 3]
            z_tab = float(sum(zs) / len(zs)) if zs else 0.0

        arm_map = {k: [pt[0], pt[1]] for k, pt in arm_map_raw.items()}
        if regularize_rect:
            arm_map = _regularize_rect_corners(arm_map)
        src = [px_map[k][:2] for k in CORNER_ORDER]
        dst = [arm_map[k] for k in CORNER_ORDER]

        H_px_to_arm = _compute_homography(src, dst)
        H_arm_to_px = np.linalg.inv(np.asarray(H_px_to_arm, dtype=np.float64)).tolist()

        # Estimate local linear scale at pad center for legacy/diagnostic consumers.
        uc = sum(p[0] for p in src) / 4.0
        vc = sum(p[1] for p in src) / 4.0
        xc, yc = _apply_homography(H_px_to_arm, uc, vc)
        xu, yu = _apply_homography(H_px_to_arm, uc + 1.0, vc)
        xv, yv = _apply_homography(H_px_to_arm, uc, vc + 1.0)
        sx_approx = float(np.hypot(xu - xc, yu - yc)) or 0.1
        sy_approx = float(np.hypot(xv - xc, yv - yc)) or 0.1
        if xu - xc < 0:
            sx_approx = -sx_approx
        if yv - yc < 0:
            sy_approx = -sy_approx

        bl_px = px_map["BL"]
        bl_arm = arm_map["BL"]
        return cls(
            u0=bl_px[0],
            v0=bl_px[1],
            x0_cm=bl_arm[0],
            y0_cm=bl_arm[1],
            sx_cm_per_px=sx_approx,
            sy_cm_per_px=sy_approx,
            c_x_cm=bl_arm[0] - sx_approx * bl_px[0],
            c_y_cm=bl_arm[1] - sy_approx * bl_px[1],
            z_table_cm=z_tab,
            transform="homography",
            H_px_to_arm=H_px_to_arm,
            H_arm_to_px=H_arm_to_px,
            pad_arm_corners_cm=arm_map,
            pad_px_corners={k: [px_map[k][0], px_map[k][1]] for k in CORNER_ORDER},
            work_area_cm=list(work_area_cm) if work_area_cm is not None else None,
            cam_orientation_deg=int(cam_orientation_deg) % 360,
        )

    @classmethod
    def recalibrate_from_image(
        cls,
        img,
        pad_arm_corners_cm: Mapping[str, Sequence[float]],
        z_table_cm: float,
        *,
        cam_orientation_deg: int = 0,
        work_area_cm: Sequence[float] | None = None,
        search_roi: tuple[int, int, int, int] | None = None,
        dark_gray_max: int = 125,
        dark_sat_max: int = 90,
    ) -> "Calibration":
        """Touch-free camera recalibration from a single photo using saved pad physical corners."""
        px_corners = detect_dark_pad_corners(
            img,
            cam_orientation_deg=cam_orientation_deg,
            work_roi=search_roi,
            dark_gray_max=dark_gray_max,
            dark_sat_max=dark_sat_max,
        )
        return cls.from_four_points(
            px_corners=px_corners,
            arm_corners_cm=pad_arm_corners_cm,
            z_table_cm=z_table_cm,
            work_area_cm=work_area_cm,
            cam_orientation_deg=cam_orientation_deg,
        )

    @classmethod
    def from_one_point_pad(
        cls,
        img,
        anchor_arm_cm: Sequence[float],
        *,
        pad_size_cm: Sequence[float] = (35.5, 24.0),
        anchor: str = "BL",
        cam_orientation_deg: int = 0,
        work_area_cm: Sequence[float] | None = None,
        search_roi: tuple[int, int, int, int] | None = None,
        dark_gray_max: int = 125,
        dark_sat_max: int = 90,
    ) -> "Calibration":
        """Build full 4-point homography calibration from ONLY 1 touched point + 1 overhead photo.

        Uses the single touched arm tip `(x0, y0, z_table)` at `anchor` (`BL`, `BR`, `TR`, `TL`,
        or `center`) together with the known physical dark pad dimensions `pad_size_cm=(W, H)` to
        derive all 4 physical pad corners, then matches them to the 4 pad corners detected in `img`.
        """
        if len(anchor_arm_cm) < 3:
            raise ValueError(f"anchor_arm_cm must be (x, y, z) in cm, got {anchor_arm_cm!r}")
        x0, y0, z0 = float(anchor_arm_cm[0]), float(anchor_arm_cm[1]), float(anchor_arm_cm[2])
        w_cm, h_cm = float(pad_size_cm[0]), float(pad_size_cm[1])
        if w_cm <= 0 or h_cm <= 0:
            raise ValueError(f"pad_size_cm must be positive, got {pad_size_cm!r}")

        anc = str(anchor).upper()
        if anc == "BL":
            x_bl, y_bl = x0, y0
        elif anc == "BR":
            x_bl, y_bl = x0 - w_cm, y0
        elif anc == "TR":
            x_bl, y_bl = x0 - w_cm, y0 - h_cm
        elif anc == "TL":
            x_bl, y_bl = x0, y0 - h_cm
        elif anc == "CENTER":
            x_bl, y_bl = x0 - 0.5 * w_cm, y0 - 0.5 * h_cm
        else:
            raise ValueError(f"anchor must be one of BL, BR, TR, TL, center; got {anchor!r}")

        pad_arm_corners = {
            "BL": [x_bl, y_bl],
            "BR": [x_bl + w_cm, y_bl],
            "TR": [x_bl + w_cm, y_bl + h_cm],
            "TL": [x_bl, y_bl + h_cm],
        }
        return cls.recalibrate_from_image(
            img,
            pad_arm_corners_cm=pad_arm_corners,
            z_table_cm=z0,
            cam_orientation_deg=cam_orientation_deg,
            work_area_cm=work_area_cm,
            search_roi=search_roi,
            dark_gray_max=dark_gray_max,
            dark_sat_max=dark_sat_max,
        )

    def px_to_arm_cm(self, u: float, v: float) -> tuple[float, float]:
        """Map image pixel (u, v) to arm-base (x_cm, y_cm), including optional parallax offset."""
        if self.transform == "homography" and self.H_px_to_arm is not None:
            x_cm, y_cm = _apply_homography(self.H_px_to_arm, float(u), float(v))
        else:
            x_cm = self.sx_cm_per_px * float(u) + self.c_x_cm
            y_cm = self.sy_cm_per_px * float(v) + self.c_y_cm
        if self.parallax_offset_cm is not None and len(self.parallax_offset_cm) == 2:
            x_cm += float(self.parallax_offset_cm[0])
            y_cm += float(self.parallax_offset_cm[1])
        return (x_cm, y_cm)

    def arm_cm_to_px(self, x_cm: float, y_cm: float) -> tuple[float, float]:
        """Inverse map from arm-base (x_cm, y_cm) to image pixel (u, v)."""
        x_val, y_val = float(x_cm), float(y_cm)
        if self.parallax_offset_cm is not None and len(self.parallax_offset_cm) == 2:
            x_val -= float(self.parallax_offset_cm[0])
            y_val -= float(self.parallax_offset_cm[1])
        if self.transform == "homography" and self.H_arm_to_px is not None:
            return _apply_homography(self.H_arm_to_px, x_val, y_val)
        u = (x_val - self.c_x_cm) / self.sx_cm_per_px
        v = (y_val - self.c_y_cm) / self.sy_cm_per_px
        return (u, v)

    def px_points_to_arm_cm(self, pts_uv) -> Any:
        """Batch-project an Nx2 array of pixel coordinates (u, v) into arm-base (x_cm, y_cm)."""
        import numpy as np

        pts = np.asarray(pts_uv, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] == 0:
            return np.zeros((0, 2), dtype=np.float64)
        if self.transform == "homography" and self.H_px_to_arm is not None:
            H = np.asarray(self.H_px_to_arm, dtype=np.float64)
            ones = np.ones((pts.shape[0], 1), dtype=np.float64)
            hom = np.hstack([pts, ones]) @ H.T
            w = hom[:, 2:3]
            out = hom[:, :2] / w
        else:
            out = np.empty_like(pts, dtype=np.float64)
            out[:, 0] = self.sx_cm_per_px * pts[:, 0] + self.c_x_cm
            out[:, 1] = self.sy_cm_per_px * pts[:, 1] + self.c_y_cm
        if self.parallax_offset_cm is not None and len(self.parallax_offset_cm) == 2:
            out[:, 0] += float(self.parallax_offset_cm[0])
            out[:, 1] += float(self.parallax_offset_cm[1])
        return out

    def px_size_to_cm(
        self,
        w_px: float,
        h_px: float,
        *,
        center_px: Sequence[float] | None = None,
    ) -> tuple[float, float]:
        """Convert axis-aligned pixel extents (w_px, h_px) to physical (len_x_cm, len_y_cm)."""
        if self.transform == "homography" and self.H_px_to_arm is not None and center_px is not None:
            u, v = float(center_px[0]), float(center_px[1])
            hw, hh = 0.5 * float(w_px), 0.5 * float(h_px)
            corners = self.px_points_to_arm_cm(
                [[u - hw, v - hh], [u + hw, v - hh], [u + hw, v + hh], [u - hw, v + hh]]
            )
            return (
                float(corners[:, 0].max() - corners[:, 0].min()),
                float(corners[:, 1].max() - corners[:, 1].min()),
            )
        return (
            abs(self.sx_cm_per_px) * float(w_px),
            abs(self.sy_cm_per_px) * float(h_px),
        )

    def work_roi_px(
        self,
        img_w: int,
        img_h: int,
        work_area_cm: Sequence[float] | None = None,
        pad_px: int = 8,
    ) -> tuple[int, int, int, int] | None:
        """Project physical work area ``[x_min, x_max, y_min, y_max]`` into clamped pixel ``(x0, y0, w, h)``."""
        area = self.work_area_cm if work_area_cm is None else [float(v) for v in work_area_cm]
        if area is None:
            return None
        x_min, x_max, y_min, y_max = area
        pts_px = [
            self.arm_cm_to_px(x_min, y_min),
            self.arm_cm_to_px(x_max, y_min),
            self.arm_cm_to_px(x_max, y_max),
            self.arm_cm_to_px(x_min, y_max),
        ]
        us = [p[0] for p in pts_px]
        vs = [p[1] for p in pts_px]
        x0 = max(0, min(img_w - 1, int(round(min(us))) - pad_px))
        y0 = max(0, min(img_h - 1, int(round(min(vs))) - pad_px))
        x1 = max(x0 + 1, min(img_w, int(round(max(us))) + pad_px))
        y1 = max(y0 + 1, min(img_h, int(round(max(vs))) + pad_px))
        return (x0, y0, x1 - x0, y1 - y0)

    def to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "transform": self.transform,
            "u0": self.u0,
            "v0": self.v0,
            "x0_cm": self.x0_cm,
            "y0_cm": self.y0_cm,
            "sx_cm_per_px": self.sx_cm_per_px,
            "sy_cm_per_px": self.sy_cm_per_px,
            "c_x_cm": self.c_x_cm,
            "c_y_cm": self.c_y_cm,
            "z_table_cm": self.z_table_cm,
        }
        if self.H_px_to_arm is not None:
            d["H_px_to_arm"] = self.H_px_to_arm
        if self.H_arm_to_px is not None:
            d["H_arm_to_px"] = self.H_arm_to_px
        if self.pad_arm_corners_cm is not None:
            d["pad_arm_corners_cm"] = self.pad_arm_corners_cm
        if self.pad_px_corners is not None:
            d["pad_px_corners"] = self.pad_px_corners
        if self.work_area_cm is not None:
            d["work_area_cm"] = self.work_area_cm
        if self.cam_orientation_deg:
            d["cam_orientation_deg"] = self.cam_orientation_deg
        if self.parallax_offset_cm is not None:
            d["parallax_offset_cm"] = [float(self.parallax_offset_cm[0]), float(self.parallax_offset_cm[1])]
        return d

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

        transform = str(data.get("transform", "homography" if "H_px_to_arm" in data else "linear"))
        z_table = float(data.get("z_table_cm", 0.0))
        work_area = data.get("work_area_cm")
        cam_orient = int(data.get("cam_orientation_deg", 0))
        parallax = data.get("parallax_offset_cm")

        if transform == "homography":
            H = data["H_px_to_arm"]
            H_inv = data.get("H_arm_to_px")
            sx = float(data.get("sx_cm_per_px", 0.1))
            sy = float(data.get("sy_cm_per_px", -0.1))
            u0 = float(data.get("u0", 0.0))
            v0 = float(data.get("v0", 0.0))
            x0 = float(data.get("x0_cm", 0.0))
            y0 = float(data.get("y0_cm", 0.0))
            return cls(
                u0=u0,
                v0=v0,
                x0_cm=x0,
                y0_cm=y0,
                sx_cm_per_px=sx,
                sy_cm_per_px=sy,
                c_x_cm=float(data.get("c_x_cm", x0 - sx * u0)),
                c_y_cm=float(data.get("c_y_cm", y0 - sy * v0)),
                z_table_cm=z_table,
                transform="homography",
                H_px_to_arm=H,
                H_arm_to_px=H_inv,
                pad_arm_corners_cm=data.get("pad_arm_corners_cm"),
                pad_px_corners=data.get("pad_px_corners"),
                work_area_cm=work_area,
                cam_orientation_deg=cam_orient,
                parallax_offset_cm=parallax,
            )

        sx = float(data["sx_cm_per_px"])
        sy = float(data["sy_cm_per_px"])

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
            transform="linear",
            pad_arm_corners_cm=data.get("pad_arm_corners_cm"),
            pad_px_corners=data.get("pad_px_corners"),
            work_area_cm=work_area,
            cam_orientation_deg=cam_orient,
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


def _fit_robust_line(pts_xy):
    """Fit a 2D line ``n_x * x + n_y * y + c = 0`` (unit normal) robustly via RANSAC + L2 refit.

    Rejects localized edge bumps (e.g. pad center leather tab or residual corner tape).
    """
    import numpy as np

    pts = np.asarray(pts_xy, dtype=np.float64)
    n_pts = len(pts)
    if n_pts < 2:
        return None

    # Deterministic pair sampling across the sorted edge points for reproducible RANSAC
    step = max(1, n_pts // 25)
    idxs = list(range(0, n_pts, step))
    if idxs[-1] != n_pts - 1:
        idxs.append(n_pts - 1)

    best_inliers = None
    best_count = -1
    best_err = float("inf")
    inlier_thresh = 2.5

    for a_i in range(len(idxs)):
        p1 = pts[idxs[a_i]]
        for b_i in range(a_i + 1, len(idxs)):
            p2 = pts[idxs[b_i]]
            d = p2 - p1
            length = float(np.hypot(d[0], d[1]))
            if length < 10.0:
                continue
            nx, ny = -d[1] / length, d[0] / length
            c = -(nx * p1[0] + ny * p1[1])
            dist = np.abs(nx * pts[:, 0] + ny * pts[:, 1] + c)
            mask = dist <= inlier_thresh
            cnt = int(np.count_nonzero(mask))
            err = float(np.mean(dist[mask])) if cnt > 0 else float("inf")
            if cnt > best_count or (cnt == best_count and err < best_err):
                best_count = cnt
                best_err = err
                best_inliers = mask

    inlier_pts = pts[best_inliers] if (best_inliers is not None and best_count >= 5) else pts
    mean = inlier_pts.mean(axis=0)
    centered = inlier_pts - mean
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    # Normal is the singular vector with smallest variance
    normal = vt[-1]
    norm = float(np.hypot(normal[0], normal[1]))
    if norm < 1e-12:
        return None
    nx, ny = float(normal[0] / norm), float(normal[1] / norm)
    c = -(nx * float(mean[0]) + ny * float(mean[1]))
    return (nx, ny, c)


def _intersect_lines(line1, line2):
    """Intersect two lines ``n_x * x + n_y * y + c = 0`` -> ``[x, y]`` or ``None``."""
    a1, b1, c1 = line1
    a2, b2, c2 = line2
    det = a1 * b2 - a2 * b1
    if abs(det) < 1e-8:
        return None
    x = (b1 * c2 - b2 * c1) / det
    y = (c1 * a2 - c2 * a1) / det
    return [float(x), float(y)]


def _fit_pad_corners_from_edges(contour, img_shape: tuple[int, int]):
    """Fit 4 straight lines to the clean middle segments of the pad contour and intersect them.

    Works for arbitrary pad rotations and ignores corner tape, rounded corners, and
    localized edge tabs (e.g., leather closure tab on top edge).
    """
    import cv2
    import numpy as np

    pts = contour.reshape(-1, 2).astype(np.float64)
    if len(pts) < 40:
        return None

    rect = cv2.minAreaRect(pts.astype(np.float32))
    box = cv2.boxPoints(rect).astype(np.float64)
    # Order box vertices clockwise around center: top-left, top-right, bottom-right, bottom-left
    s = box[:, 0] + box[:, 1]
    d = box[:, 0] - box[:, 1]
    b_tl = box[int(np.argmin(s))]
    b_br = box[int(np.argmax(s))]
    b_tr = box[int(np.argmax(d))]
    b_bl = box[int(np.argmin(d))]
    edges = [
        (b_tl, b_tr),  # top
        (b_tr, b_br),  # right
        (b_br, b_bl),  # bottom
        (b_bl, b_tl),  # left
    ]

    # Compute perpendicular distance and along-edge parameter t in [0, 1] for each contour point
    edge_pts: list[list[np.ndarray]] = [[] for _ in range(4)]
    edge_meta = []
    for p0, p1 in edges:
        v = p1 - p0
        length = float(np.hypot(v[0], v[1]))
        if length < 20.0:
            return None
        u_dir = v / length
        n_dir = np.array([-u_dir[1], u_dir[0]], dtype=np.float64)
        edge_meta.append((p0, u_dir, n_dir, length))

    rel_vecs = [pts - p0 for p0, _, _, _ in edge_meta]
    t_vals = [(rv @ u_dir) / length for rv, (_, u_dir, _, length) in zip(rel_vecs, edge_meta)]
    d_vals = [np.abs(rv @ n_dir) for rv, (_, _, n_dir, _) in zip(rel_vecs, edge_meta)]

    # Assign each contour point to its nearest edge, keeping only middle [0.18, 0.82] span
    # (excludes rounded/taped corners!) and within 12% of the orthogonal dimension.
    d_stack = np.stack(d_vals, axis=1)  # (N, 4)
    nearest = np.argmin(d_stack, axis=1)
    max_perp = [0.15 * edge_meta[(i + 1) % 4][3] for i in range(4)]

    for i in range(4):
        t = t_vals[i]
        d_perp = d_vals[i]
        sel = (nearest == i) & (t >= 0.18) & (t <= 0.82) & (d_perp <= max_perp[i])
        if np.count_nonzero(sel) < 12:
            # Relax span slightly if an edge is short/occluded
            sel = (nearest == i) & (t >= 0.10) & (t <= 0.90) & (d_perp <= max_perp[i])
        if np.count_nonzero(sel) < 8:
            return None
        edge_pts[i] = pts[sel]

    lines = [_fit_robust_line(ep) for ep in edge_pts]
    if any(ln is None for ln in lines):
        return None

    # Intersect adjacent edges: top∩left = TL, top∩right = TR, bottom∩right = BR, bottom∩left = BL
    img_tl = _intersect_lines(lines[0], lines[3])
    img_tr = _intersect_lines(lines[0], lines[1])
    img_br = _intersect_lines(lines[2], lines[1])
    img_bl = _intersect_lines(lines[2], lines[3])
    corners = (img_tl, img_tr, img_br, img_bl)
    if any(c is None for c in corners):
        return None

    # Sanity-check that intersected corners lie reasonably near the image bounds
    h_img, w_img = img_shape
    margin = max(h_img, w_img) * 0.15
    for cx, cy in corners:
        if not (-margin <= cx <= w_img + margin and -margin <= cy <= h_img + margin):
            return None
    return tuple(np.asarray(c, dtype=np.float64) for c in corners)


def detect_dark_pad_corners(
    img,
    *,
    cam_orientation_deg: int = 0,
    work_roi: tuple[int, int, int, int] | None = None,
    dark_gray_max: int = 125,
    dark_sat_max: int = 90,
) -> dict[str, list[float]]:
    """Detect the 4 corners of the dark pad in ``img`` and map them to physical ``BL, BR, TR, TL``.

    Fits 4 straight lines to the clean middle boundary segments of the dark pad contour
    (ignoring corner tape, rounded corners, and small edge tabs) and intersects them to
    recover sharp physical corners. Falls back to polygonal hull extrema if edge fitting fails.
    """
    import cv2
    import numpy as np
    from .vision import _odd_int, _roi_mask

    orient = int(cam_orientation_deg) % 360
    if orient not in _ORIENTATION_TO_PHYSICAL:
        raise ValueError(f"cam_orientation_deg must be one of 0, 90, 180, 270; got {cam_orientation_deg}")

    h_img, w_img = img.shape[:2]
    roi_mask, roi_area = _roi_mask(h_img, w_img, work_roi)
    ref_dim = min(int(work_roi[2]), int(work_roi[3])) if work_roi is not None else min(h_img, w_img)

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    dark = ((gray <= dark_gray_max) & (hsv[..., 1] <= dark_sat_max)).astype(np.uint8) * 255
    dark = cv2.bitwise_and(dark, roi_mask)
    k_open = _odd_int(int(ref_dim * 0.05), low=9, high=21)
    k_close = _odd_int(int(ref_dim * 0.03), low=7, high=15)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((k_open, k_open), np.uint8))
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((k_close, k_close), np.uint8))

    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    min_area = 0.02 * roi_area
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]
    if not cnts:
        raise RuntimeError("No dark pad contour found")
    # Prefer interior dark contours (the desk pad) over border-touching background clutter
    # (e.g., chairs/jackets at frame edges) when searching without a tight work_roi.
    if work_roi is None and len(cnts) > 1:
        interior = []
        for c in cnts:
            bx, by, bw, bh = cv2.boundingRect(c)
            if bx > 2 and by > 2 and (bx + bw) < (w_img - 2) and (by + bh) < (h_img - 2):
                interior.append(c)
        if interior:
            cnts = interior
    best = max(cnts, key=cv2.contourArea)

    img_ordered = _fit_pad_corners_from_edges(best, (h_img, w_img))
    if img_ordered is None:
        hull = cv2.convexHull(best).reshape(-1, 2).astype(np.float64)
        peri = cv2.arcLength(hull.astype(np.float32), True)
        quad = None
        for eps_frac in (0.02, 0.03, 0.04, 0.05, 0.06):
            approx = cv2.approxPolyDP(hull.astype(np.float32), eps_frac * peri, True).reshape(-1, 2)
            if len(approx) == 4:
                quad = approx.astype(np.float64)
                break

        pts = quad if quad is not None else hull
        s = pts[:, 0] + pts[:, 1]
        d = pts[:, 0] - pts[:, 1]
        img_tl = pts[int(np.argmin(s))]
        img_br = pts[int(np.argmax(s))]
        img_tr = pts[int(np.argmax(d))]
        img_bl = pts[int(np.argmin(d))]
        img_ordered = (img_tl, img_tr, img_br, img_bl)

    phys_labels = _ORIENTATION_TO_PHYSICAL[orient]
    return {
        label: [round(float(pt[0]), 2), round(float(pt[1]), 2)]
        for label, pt in zip(phys_labels, img_ordered)
    }


def load_reference_pad_arm_corners(
    ref_path: str | os.PathLike[str] | None = None,
) -> tuple[dict[str, list[float]], float, list[float] | None]:
    """Load saved physical pad corners (BL, BR, TR, TL) and z_table_cm from calib.json or calib_points.json."""
    if ref_path is not None and os.path.exists(ref_path):
        data = json.load(open(ref_path, "r", encoding="utf-8"))
        if "pad_arm_corners_cm" in data and data["pad_arm_corners_cm"]:
            return (
                _normalize_corners(data["pad_arm_corners_cm"]),
                float(data.get("z_table_cm", 0.0)),
                data.get("work_area_cm"),
            )
        if "points" in data and all(k in data["points"] for k in CORNER_ORDER):
            # Legacy edge/panthera/calib_points.json (tip is in metres)
            pts = {k: [float(v) * 100.0 for v in data["points"][k]["tip"]] for k in CORNER_ORDER}
            z_tab = sum(pts[k][2] for k in CORNER_ORDER) / 4.0
            return ({k: pts[k][:2] for k in CORNER_ORDER}, z_tab, None)

    legacy = os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "panthera", "calib_points.json")
    )
    if os.path.exists(legacy):
        data = json.load(open(legacy, "r", encoding="utf-8"))
        if "points" in data and all(k in data["points"] for k in CORNER_ORDER):
            pts = {k: [float(v) * 100.0 for v in data["points"][k]["tip"]] for k in CORNER_ORDER}
            z_tab = sum(pts[k][2] for k in CORNER_ORDER) / 4.0
            return ({k: pts[k][:2] for k in CORNER_ORDER}, z_tab, None)

    raise FileNotFoundError(
        "No reference pad_arm_corners_cm found; run --mode four-point once or pass --ref-calib."
    )


def detect_calibration_marker(
    img,
    *,
    sat_min: int = 80,
    val_min: int = 80,
    min_area_px: float = 100.0,
) -> tuple[float, float, float, float]:
    """Locate a calibration marker blob in an overhead BGR image."""
    import cv2
    import numpy as np

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 1] >= sat_min) & (hsv[..., 2] >= val_min)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area_px]
    if not cnts:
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
        description="Pixel <-> arm-base XY calibration (linear or 4-point homography)."
    )
    ap.add_argument(
        "--mode",
        choices=("single", "two-point", "four-point", "reproject"),
        default="single",
        help="Calibration mode: single, two-point, four-point (homography), or reproject (touch-free).",
    )
    ap.add_argument("--out", default=DEFAULT_CALIB_PATH, help="Output calib.json path")
    ap.add_argument("--cam-ip", default="10.30.246.196", help="PineaCAM IP address")
    ap.add_argument("--img", help="Offline image path")
    ap.add_argument(
        "--cam-orientation",
        type=int,
        choices=(0, 90, 180, 270),
        default=0,
        help="Camera rotation around overhead normal (180 = opposite side of table).",
    )
    ap.add_argument(
        "--work-area-cm",
        help="Optional physical workspace bounds xmin,xmax,ymin,ymax (cm) for auto pixel ROI.",
    )
    ap.add_argument(
        "--search-roi",
        help="Optional pixel search ROI x0,y0,w,h when auto-detecting dark pad corners.",
    )
    ap.add_argument(
        "--ref-calib",
        help="Reference calib.json (or calib_points.json) supplying saved pad_arm_corners_cm for --mode reproject.",
    )

    # Single-point options
    ap.add_argument("--arm-cm", help="Offline arm tip coordinate x,y,z in cm")
    ap.add_argument("--px", help="Calibration point pixel u,v")
    ap.add_argument(
        "--pad-cm",
        default="35.5,24.0",
        help="Known dark pad physical size W,H in cm for 1-point homography (default: 35.5,24.0)",
    )
    ap.add_argument(
        "--anchor",
        choices=("BL", "BR", "TR", "TL", "center"),
        default="BL",
        help="Which pad point the arm touches in 1-point homography mode (default: BL)",
    )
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

    # Four-point options (BL, BR, TR, TL)
    for key in ("bl", "br", "tr", "tl"):
        ap.add_argument(f"--arm-cm-{key}", help=f"Pad {key.upper()} arm tip x,y,z in cm")
        ap.add_argument(f"--px-{key}", help=f"Pad {key.upper()} image pixel u,v")
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = build_arg_parser()
    args = ap.parse_args(argv)
    used_hardware = False
    work_area = list(_parse_floats(args.work_area_cm, 4, "--work-area-cm")) if args.work_area_cm else None
    search_roi = (
        tuple(int(v) for v in _parse_floats(args.search_roi, 4, "--search-roi"))
        if args.search_roi
        else None
    )

    if args.mode == "single":
        if args.arm_cm:
            x0, y0, z0 = _parse_floats(args.arm_cm, 3, "--arm-cm")
        else:
            print(f"Place arm tip on the calibration point ({args.anchor}), then press Enter...", flush=True)
            input()
            x0, y0, z0 = read_arm_tip_cm()
            used_hardware = True
            print(f"Read arm tip: ({x0:.2f}, {y0:.2f}, {z0:.2f}) cm", flush=True)

        # If neither --cm-per-px nor --marker-cm is given, build full 4-point homography
        # directly from this 1 touched point + known dark pad physical size + 1 overhead photo.
        if args.cm_per_px is None and args.marker_cm is None:
            pad_w_cm, pad_h_cm = _parse_floats(args.pad_cm, 2, "--pad-cm")
            img = _load_or_grab_image(args.img, args.cam_ip)
            calib = Calibration.from_one_point_pad(
                img,
                anchor_arm_cm=(x0, y0, z0),
                pad_size_cm=(pad_w_cm, pad_h_cm),
                anchor=args.anchor,
                cam_orientation_deg=args.cam_orientation,
                work_area_cm=work_area,
                search_roi=search_roi,
            )
        else:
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
            else:
                mw_cm, mh_cm = _parse_floats(args.marker_cm, 2, "--marker-cm")
                if marker_wh_px is None:
                    img = _load_or_grab_image(args.img, args.cam_ip)
                    _, _, mw, mh = detect_calibration_marker(img)
                    marker_wh_px = (mw, mh)
                if marker_wh_px[0] <= 0 or marker_wh_px[1] <= 0:
                    raise ValueError("Detected marker size must be positive")
                cm_per_px = (mw_cm / marker_wh_px[0], mh_cm / marker_wh_px[1])

            calib = Calibration.from_single_point(
                u0=u0,
                v0=v0,
                x0_cm=x0,
                y0_cm=y0,
                z_table_cm=z0,
                cm_per_px=cm_per_px,
                flip_x=args.flip_x,
                flip_y=args.flip_y,
                work_area_cm=work_area,
            )
    elif args.mode == "two-point":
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

        calib = Calibration.from_two_points(p1_px, p1_arm, p2_px, p2_arm, work_area_cm=work_area)
    elif args.mode == "four-point":
        arm_corners: dict[str, tuple[float, ...]] = {}
        for key in CORNER_ORDER:
            raw = getattr(args, f"arm_cm_{key.lower()}")
            if raw:
                arm_corners[key] = _parse_floats(raw, 3, f"--arm-cm-{key.lower()}")
            else:
                print(f"Place arm tip on pad corner {key}, then press Enter...", flush=True)
                input()
                arm_corners[key] = read_arm_tip_cm()
                used_hardware = True
                p = arm_corners[key]
                print(f"{key} arm tip: ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) cm", flush=True)

        px_raw = {key: getattr(args, f"px_{key.lower()}") for key in CORNER_ORDER}
        if all(px_raw.values()):
            px_corners = {
                key: list(_parse_floats(px_raw[key], 2, f"--px-{key.lower()}"))
                for key in CORNER_ORDER
            }
        else:
            img = _load_or_grab_image(args.img, args.cam_ip)
            px_corners = detect_dark_pad_corners(
                img,
                cam_orientation_deg=args.cam_orientation,
                work_roi=search_roi,
            )
            print(f"Detected pad corners (orientation={args.cam_orientation}): {px_corners}", flush=True)

        calib = Calibration.from_four_points(
            px_corners=px_corners,
            arm_corners_cm=arm_corners,
            work_area_cm=work_area,
            cam_orientation_deg=args.cam_orientation,
        )
    else:  # reproject (touch-free camera recalibration)
        ref_path = args.ref_calib or args.out
        pad_arm_corners, z_tab, ref_work_area = load_reference_pad_arm_corners(ref_path)
        img = _load_or_grab_image(args.img, args.cam_ip)
        calib = Calibration.recalibrate_from_image(
            img,
            pad_arm_corners_cm=pad_arm_corners,
            z_table_cm=z_tab,
            cam_orientation_deg=args.cam_orientation,
            work_area_cm=work_area if work_area is not None else ref_work_area,
            search_roi=search_roi,
        )

    saved_path = calib.save(args.out)
    print(f"Saved calibration to {saved_path}:", flush=True)
    print(json.dumps(calib.to_dict(), indent=2), flush=True)
    if used_hardware:
        sys.stdout.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
