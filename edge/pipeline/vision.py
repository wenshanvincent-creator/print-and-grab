"""Overhead single-frame scene detection for workpieces (inside dark area) and boxes (outside).

Detects:
  1. Dark work area (深色区域) — largest dark low-saturation pad contour (or manual ROI).
  2. Workpieces (工件) inside the dark area — bright/colored blobs with center, axis-aligned
     X/Y pixel extents, and physical arm-base coordinates & lengths via Calibration.
  3. Boxes (盒子) outside the dark area — contours on the surrounding light desk.
  4. Row-major numbering (left-to-right, top-to-bottom, 1-based) for both parts and boxes.
  5. Parity assignment: odd parts -> odd boxes, even parts -> even boxes (cycling if more
     parts than boxes of that parity; box_id=None only if no box of that parity exists).
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

from .calibrate import Calibration


def _odd_int(value: int, low: int = 3, high: int = 31) -> int:
    v = max(low, min(high, int(value)))
    return v if v % 2 == 1 else v + 1


def _roi_mask(h_img: int, w_img: int, roi: tuple[int, int, int, int] | None):
    import numpy as np

    if roi is None:
        return np.full((h_img, w_img), 255, dtype=np.uint8), float(h_img * w_img)
    x0, y0, rw, rh = (int(v) for v in roi)
    x0 = max(0, min(w_img - 1, x0))
    y0 = max(0, min(h_img - 1, y0))
    rw = max(1, min(w_img - x0, rw))
    rh = max(1, min(h_img - y0, rh))
    mask = np.zeros((h_img, w_img), dtype=np.uint8)
    mask[y0 : y0 + rh, x0 : x0 + rw] = 255
    return mask, float(rw * rh)


def detect_dark_area(
    img,
    *,
    dark_gray_max: int = 125,
    dark_sat_max: int = 90,
    min_dark_area_ratio: float = 0.02,
    dark_roi: tuple[int, int, int, int] | None = None,
    work_roi: tuple[int, int, int, int] | None = None,
):
    """Segment the dark work area and return `(filled_mask, [x0, y0, w, h])`."""
    import cv2
    import numpy as np

    h_img, w_img = img.shape[:2]
    if dark_roi is not None:
        x0, y0, rw, rh = (int(v) for v in dark_roi)
        x0 = max(0, min(w_img - 1, x0))
        y0 = max(0, min(h_img - 1, y0))
        rw = max(1, min(w_img - x0, rw))
        rh = max(1, min(h_img - y0, rh))
        mask = np.zeros((h_img, w_img), dtype=np.uint8)
        mask[y0 : y0 + rh, x0 : x0 + rw] = 255
        return mask, [x0, y0, rw, rh]

    roi_mask, roi_area = _roi_mask(h_img, w_img, work_roi)
    ref_dim = min(int(work_roi[2]), int(work_roi[3])) if work_roi is not None else min(h_img, w_img)

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    dark = ((gray <= dark_gray_max) & (hsv[..., 1] <= dark_sat_max)).astype(np.uint8) * 255
    dark = cv2.bitwise_and(dark, roi_mask)
    k_open = _odd_int(int(ref_dim * 0.08), low=15, high=27)
    k_close = _odd_int(int(ref_dim * 0.045), low=9, high=19)
    # Open BEFORE close to sever narrow external bridges (e.g., parked gripper rail)
    # without breaking the large dark pad; RETR_EXTERNAL + filled draw closes interior part holes.
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((k_open, k_open), np.uint8))
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((k_close, k_close), np.uint8))

    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = min_dark_area_ratio * roi_area
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]

    if not cnts:
        # Adaptive fallback: Otsu dark region with low saturation
        _, otsu_dark = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        otsu_dark = cv2.bitwise_and(otsu_dark, (hsv[..., 1] <= dark_sat_max).astype(np.uint8) * 255)
        otsu_dark = cv2.bitwise_and(otsu_dark, roi_mask)
        otsu_dark = cv2.morphologyEx(otsu_dark, cv2.MORPH_OPEN, np.ones((k_open, k_open), np.uint8))
        otsu_dark = cv2.morphologyEx(otsu_dark, cv2.MORPH_CLOSE, np.ones((k_close, k_close), np.uint8))
        cnts, _ = cv2.findContours(otsu_dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]

    if not cnts:
        raise RuntimeError("Dark work area not found in image")

    best = max(cnts, key=cv2.contourArea)
    hull = cv2.convexHull(best)
    mask = np.zeros((h_img, w_img), dtype=np.uint8)
    cv2.drawContours(mask, [hull], -1, 255, -1)
    x0, y0, rw, rh = cv2.boundingRect(hull)
    return mask, [int(x0), int(y0), int(rw), int(rh)]


def sort_row_major(
    items: list[dict[str, Any]],
    *,
    row_tol_px: float | None = None,
    height_key: str = "size_px",
    height_index: int = 1,
) -> list[dict[str, Any]]:
    """Sort detected items left-to-right, top-to-bottom (row-major) and assign 1-based IDs.

    Items whose vertical centers `v` lie within `row_tol_px` (default `0.5 * median_h`)
    are clustered into the same row; rows are ordered top-to-bottom and items within
    each row are ordered left-to-right by `u`.
    """
    if not items:
        return []

    if row_tol_px is None:
        heights = sorted(float(it[height_key][height_index]) for it in items)
        mid = len(heights) // 2
        median_h = heights[mid] if len(heights) % 2 == 1 else 0.5 * (heights[mid - 1] + heights[mid])
        tol = max(10.0, 0.5 * median_h)
    else:
        tol = float(row_tol_px)

    by_v = sorted(items, key=lambda it: (it["px"][1], it["px"][0]))
    rows: list[list[dict[str, Any]]] = []
    row_ref_v: list[float] = []

    for item in by_v:
        v = float(item["px"][1])
        if not rows or abs(v - row_ref_v[-1]) > tol:
            rows.append([item])
            row_ref_v.append(v)
        else:
            rows[-1].append(item)
            row_ref_v[-1] = sum(float(x["px"][1]) for x in rows[-1]) / len(rows[-1])

    ordered: list[dict[str, Any]] = []
    for row in rows:
        row.sort(key=lambda it: it["px"][0])
        ordered.extend(row)

    for idx, item in enumerate(ordered, start=1):
        item["id"] = idx
    return ordered


def _refine_open_box_cavity(
    gray,
    cnt,
    x0: int,
    y0: int,
    bw: int,
    bh: int,
) -> tuple[float, float, list[int]]:
    """Refine an open cardboard box with an unfolded flat lid to target its darker cavity.

    Detects an internal wall/hinge shadow trough splitting a darker shadowed cavity
    from a brighter flat unfolded lid. Uniform synthetic boxes and lidless boxes are
    returned unchanged.
    """
    import cv2
    import numpy as np

    M = cv2.moments(cnt)
    u_orig = float(M["m10"] / M["m00"]) if M["m00"] > 0 else float(x0 + 0.5 * bw)
    v_orig = float(M["m01"] / M["m00"]) if M["m00"] > 0 else float(y0 + 0.5 * bh)
    bbox_orig = [int(x0), int(y0), int(bw), int(bh)]

    if bw < 60 or bh < 60:
        return u_orig, v_orig, bbox_orig

    patch = gray[y0 : y0 + bh, x0 : x0 + bw]
    if float(np.std(patch)) < 4.0:
        return u_orig, v_orig, bbox_orig

    # Search along vertical (horizontal hinge) and horizontal (vertical hinge) axes
    best_split = None  # (score, axis, split_idx, keep_first)
    for axis in (0, 1):
        # axis=0 -> split rows (horizontal hinge line); axis=1 -> split cols (vertical hinge)
        length = bh if axis == 0 else bw
        orth = bw if axis == 0 else bh
        if length < 80 or orth < 40:
            continue
        pad_o = max(4, int(orth * 0.15))
        if axis == 0:
            interior = patch[:, pad_o : bw - pad_o]
            profile = interior.mean(axis=1).astype(np.float64)
        else:
            interior = patch[pad_o : bh - pad_o, :]
            profile = interior.mean(axis=0).astype(np.float64)

        # Smooth 1D profile with 5-px moving average
        kernel = np.ones(5, dtype=np.float64) / 5.0
        smooth = np.convolve(profile, kernel, mode="same")

        lo = int(length * 0.35)
        hi = int(length * 0.70)
        if hi - lo < 10:
            continue

        # Find deepest dark trough in [lo, hi]
        rel_idx = int(np.argmin(smooth[lo:hi]))
        split_idx = lo + rel_idx
        trough_val = float(smooth[split_idx])

        part_a = interior[:split_idx, :] if axis == 0 else interior[:, :split_idx]
        part_b = interior[split_idx:, :] if axis == 0 else interior[:, split_idx:]
        if part_a.size < 100 or part_b.size < 100:
            continue

        p25_a = float(np.percentile(part_a, 25))
        p25_b = float(np.percentile(part_b, 25))
        med_a = float(np.median(part_a))
        med_b = float(np.median(part_b))

        trough_depth = min(med_a, med_b) - trough_val
        brightness_gap = abs(p25_a - p25_b)
        if trough_depth >= 5.0 and brightness_gap >= 6.0:
            keep_first = p25_a < p25_b
            kept_len = split_idx if keep_first else (length - split_idx)
            # Reject thin wall-shadow strips (a real box cavity is compact, not a sliver)
            aspect = max(kept_len, orth) / max(1.0, float(min(kept_len, orth)))
            if aspect > 2.3:
                continue
            score = brightness_gap + 0.5 * trough_depth
            if best_split is None or score > best_split[0]:
                best_split = (score, axis, split_idx, keep_first)

    if best_split is None:
        return u_orig, v_orig, bbox_orig

    _, axis, split_idx, keep_first = best_split
    cm = np.zeros((bh, bw), dtype=np.uint8)
    shifted = cnt - np.array([[[x0, y0]]], dtype=cnt.dtype)
    cv2.drawContours(cm, [shifted], -1, 255, -1)
    if axis == 0:
        if keep_first:
            cm[split_idx:, :] = 0
        else:
            cm[:split_idx, :] = 0
    else:
        if keep_first:
            cm[:, split_idx:] = 0
        else:
            cm[:, :split_idx] = 0

    ys, xs = np.where(cm > 0)
    if xs.size < 100:
        return u_orig, v_orig, bbox_orig

    cx0 = int(x0 + xs.min())
    cy0 = int(y0 + ys.min())
    cbw = int(xs.max() - xs.min() + 1)
    cbh = int(ys.max() - ys.min() + 1)
    u_new = float(x0 + xs.mean())
    v_new = float(y0 + ys.mean())
    return u_new, v_new, [cx0, cy0, cbw, cbh]


def _contour_area_cm2(cnt, calib: Calibration) -> float:
    """Compute physical area (cm^2) of an OpenCV contour projected onto the arm-base XY plane."""
    import numpy as np

    pts = calib.px_points_to_arm_cm(cnt.reshape(-1, 2))
    if pts.shape[0] < 3:
        return 0.0
    x = pts[:, 0]
    y = pts[:, 1]
    return float(0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def sort_row_major_arm(
    items: list[dict[str, Any]],
    *,
    row_tol_cm: float | None = None,
) -> list[dict[str, Any]]:
    """Sort items in physical arm-base coordinates (far-to-near Y, left-to-right X) and assign 1-based IDs.

    Because arm-base coordinates are camera-invariant, numbering remains identical
    regardless of which side of the table the camera is mounted on (0/90/180/270 deg).
    """
    if not items:
        return []

    if row_tol_cm is None:
        extents = [float(it["len_y_cm"]) for it in items if "len_y_cm" in it]
        if extents:
            extents.sort()
            mid = len(extents) // 2
            med = extents[mid] if len(extents) % 2 == 1 else 0.5 * (extents[mid - 1] + extents[mid])
            tol = max(2.0, 0.5 * med)
        else:
            tol = 4.0
    else:
        tol = float(row_tol_cm)

    # Top-to-bottom in standard overhead view == descending arm Y; left-to-right == ascending arm X.
    by_y = sorted(items, key=lambda it: (-float(it["arm_cm"][1]), float(it["arm_cm"][0])))
    rows: list[list[dict[str, Any]]] = []
    row_ref_y: list[float] = []

    for item in by_y:
        y = float(item["arm_cm"][1])
        if not rows or abs(y - row_ref_y[-1]) > tol:
            rows.append([item])
            row_ref_y.append(y)
        else:
            rows[-1].append(item)
            row_ref_y[-1] = sum(float(x["arm_cm"][1]) for x in rows[-1]) / len(rows[-1])

    ordered: list[dict[str, Any]] = []
    for row in rows:
        row.sort(key=lambda it: float(it["arm_cm"][0]))
        ordered.extend(row)

    for idx, item in enumerate(ordered, start=1):
        item["id"] = idx
    return ordered


def assign_parts_to_boxes(
    parts: list[dict[str, Any]],
    boxes: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Assign odd parts to odd boxes and even parts to even boxes (cycling per parity)."""
    odd_boxes = [int(b["id"]) for b in boxes if int(b["id"]) % 2 == 1]
    even_boxes = [int(b["id"]) for b in boxes if int(b["id"]) % 2 == 0]

    odd_idx = 0
    even_idx = 0
    assignments: list[dict[str, Any]] = []

    for part in parts:
        pid = int(part["id"])
        if pid % 2 == 1:
            parity = "odd"
            if odd_boxes:
                box_id: int | None = odd_boxes[odd_idx % len(odd_boxes)]
                odd_idx += 1
            else:
                box_id = None
        else:
            parity = "even"
            if even_boxes:
                box_id = even_boxes[even_idx % len(even_boxes)]
                even_idx += 1
            else:
                box_id = None
        part["box_id"] = box_id
        assignments.append({"part_id": pid, "box_id": box_id, "parity": parity})

    return assignments


def detect_scene(
    img,
    calib: Calibration,
    *,
    dark_gray_max: int = 125,
    dark_sat_max: int = 90,
    min_dark_area_ratio: float = 0.02,
    dark_roi: tuple[int, int, int, int] | None = None,
    work_roi: tuple[int, int, int, int] | None = None,
    pad_erode_px: int | None = None,
    pad_dilate_px: int | None = None,
    part_sat_min: int = 60,
    part_val_min: int = 60,
    part_gray_min: int = 135,
    min_part_area_px: float = 120.0,
    max_part_area_ratio: float = 0.5,
    exclude_edge_parts: bool = True,
    box_bg_diff_min: int = 55,
    box_hsv_lower: tuple[int, int, int] | None = None,
    box_hsv_upper: tuple[int, int, int] | None = None,
    min_box_area_px: float = 2500.0,
    min_box_fill_ratio: float = 0.35,
    max_box_area_ratio: float = 0.4,
    max_box_dark_frac: float = 0.70,
    subtle_box_diff_min: float = 5.0,
    subtle_box_gray_min: int = 140,
    min_subtle_box_area_px: float = 2500.0,
    min_box_area_cm2: float | None = None,
    row_tol_px: float | None = None,
    row_tol_cm: float | None = None,
    sort_by: str = "auto",
) -> dict[str, Any]:
    """Detect dark work area, workpieces inside it, and boxes outside it from one BGR frame.

    Returns:
        {
            "parts": [
                {
                    "id": int,
                    "px": [u, v],
                    "arm_cm": [x, y],
                    "size_px": [w, h],
                    "len_x_cm": float,
                    "len_y_cm": float,
                    "box_id": int | None,
                },
                ...
            ],
            "boxes": [
                {
                    "id": int,
                    "px": [u, v],
                    "arm_cm": [x, y],
                    "bbox_px": [x0, y0, w, h],
                },
                ...
            ],
            "assignments": [
                {"part_id": int, "box_id": int | None, "parity": "odd" | "even"},
                ...
            ],
            "dark_area_bbox_px": [x0, y0, w, h],
        }
    """
    import cv2
    import numpy as np

    h_img, w_img = img.shape[:2]
    if work_roi is None and getattr(calib, "work_area_cm", None) is not None:
        work_roi = calib.work_roi_px(w_img, h_img)
    roi_mask, roi_area = _roi_mask(h_img, w_img, work_roi)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # 1. Dark work area
    pad_mask, dark_bbox = detect_dark_area(
        img,
        dark_gray_max=dark_gray_max,
        dark_sat_max=dark_sat_max,
        min_dark_area_ratio=min_dark_area_ratio,
        dark_roi=dark_roi,
        work_roi=work_roi,
    )
    pad_w, pad_h = dark_bbox[2], dark_bbox[3]
    pad_area = float(cv2.countNonZero(pad_mask))

    # 2. Workpieces inside dark area
    erode_k = (
        _odd_int(pad_erode_px, low=1, high=51)
        if pad_erode_px is not None
        else _odd_int(int(min(pad_w, pad_h) * 0.03), low=3, high=11)
    )
    inner_mask = (
        cv2.erode(
            pad_mask,
            np.ones((erode_k, erode_k), np.uint8),
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        )
        if erode_k > 1
        else pad_mask
    )
    inv_inner_mask = cv2.bitwise_not(inner_mask)

    part_fg = (
        ((hsv[..., 1] >= part_sat_min) & (hsv[..., 2] >= part_val_min))
        | (gray >= part_gray_min)
    ).astype(np.uint8) * 255
    part_fg = cv2.bitwise_and(part_fg, inner_mask)
    part_fg = cv2.morphologyEx(part_fg, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    part_fg = cv2.morphologyEx(part_fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    part_cnts, _ = cv2.findContours(part_fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    parts: list[dict[str, Any]] = []
    for cnt in part_cnts:
        area = cv2.contourArea(cnt)
        if area < min_part_area_px or (pad_area > 0 and area > max_part_area_ratio * pad_area):
            continue
        if exclude_edge_parts:
            cm = np.zeros((h_img, w_img), dtype=np.uint8)
            cv2.drawContours(cm, [cnt], -1, 255, -1)
            if cv2.countNonZero(cv2.bitwise_and(cv2.dilate(cm, np.ones((5, 5), np.uint8)), inv_inner_mask)) > 0:
                continue
        x0, y0, bw, bh = cv2.boundingRect(cnt)
        M = cv2.moments(cnt)
        if M["m00"] > 0:
            u = float(M["m10"] / M["m00"])
            v = float(M["m01"] / M["m00"])
        else:
            u = float(x0 + 0.5 * bw)
            v = float(y0 + 0.5 * bh)

        x_cm, y_cm = calib.px_to_arm_cm(u, v)
        if getattr(calib, "transform", "linear") == "homography":
            arm_pts = calib.px_points_to_arm_cm(cnt.reshape(-1, 2))
            len_x_cm = float(arm_pts[:, 0].max() - arm_pts[:, 0].min())
            len_y_cm = float(arm_pts[:, 1].max() - arm_pts[:, 1].min())
        else:
            len_x_cm, len_y_cm = calib.px_size_to_cm(bw, bh)
        parts.append(
            {
                "id": 0,
                "px": [round(u, 2), round(v, 2)],
                "arm_cm": [round(x_cm, 3), round(y_cm, 3)],
                "size_px": [float(bw), float(bh)],
                "len_x_cm": round(len_x_cm, 3),
                "len_y_cm": round(len_y_cm, 3),
                "box_id": None,
            }
        )

    # 3. Boxes outside dark area (restricted to work_roi if set)
    dilate_k = (
        _odd_int(pad_dilate_px, low=1, high=51)
        if pad_dilate_px is not None
        else _odd_int(int(min(pad_w, pad_h) * 0.04), low=5, high=15)
    )
    outer_pad = (
        cv2.dilate(pad_mask, np.ones((dilate_k, dilate_k), np.uint8))
        if dilate_k > 1
        else pad_mask
    )
    outside_mask = cv2.bitwise_and(cv2.bitwise_not(outer_pad), roi_mask)

    boxes: list[dict[str, Any]] = []
    if box_hsv_lower is not None and box_hsv_upper is not None:
        box_fg = cv2.inRange(
            hsv,
            np.array(box_hsv_lower, dtype=np.uint8),
            np.array(box_hsv_upper, dtype=np.uint8),
        )
        box_fg = cv2.bitwise_and(box_fg, outside_mask)
        box_fg = cv2.morphologyEx(box_fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        box_fg = cv2.morphologyEx(box_fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        box_cnts, _ = cv2.findContours(box_fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in box_cnts:
            area = cv2.contourArea(cnt)
            if area < min_box_area_px or area > max_box_area_ratio * roi_area:
                continue
            if min_box_area_cm2 is not None and _contour_area_cm2(cnt, calib) < min_box_area_cm2:
                continue
            x0, y0, bw, bh = cv2.boundingRect(cnt)
            if bw < 10 or bh < 10:
                continue
            M = cv2.moments(cnt)
            u = float(M["m10"] / M["m00"]) if M["m00"] > 0 else float(x0 + 0.5 * bw)
            v = float(M["m01"] / M["m00"]) if M["m00"] > 0 else float(y0 + 0.5 * bh)
            x_cm, y_cm = calib.px_to_arm_cm(u, v)
            boxes.append(
                {
                    "id": 0,
                    "px": [round(u, 2), round(v, 2)],
                    "arm_cm": [round(x_cm, 3), round(y_cm, 3)],
                    "bbox_px": [int(x0), int(y0), int(bw), int(bh)],
                }
            )
    else:
        outside_pixels = img[outside_mask > 0]
        if outside_pixels.size > 0:
            # Estimate light desk background using 80th percentile so dark arm/boxes don't bias it
            bg_bgr = np.percentile(outside_pixels, 80, axis=0).astype(np.int16)
            bg_gray = float(np.percentile(gray[outside_mask > 0], 80))
            diff = np.max(np.abs(img.astype(np.int16) - bg_bgr), axis=2)

            # Pass 1: high-contrast / colored boxes (e.g. tan cardboard, colored bins)
            p1_fg = ((diff >= box_bg_diff_min) & (outside_mask > 0)).astype(np.uint8) * 255
            p1_fg = cv2.morphologyEx(p1_fg, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            p1_fg = cv2.morphologyEx(p1_fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            p1_cnts, _ = cv2.findContours(p1_fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            p1_exclude = np.zeros((h_img, w_img), dtype=np.uint8)
            for cnt in p1_cnts:
                area = cv2.contourArea(cnt)
                if area < min_box_area_px or area > max_box_area_ratio * roi_area:
                    continue
                x0, y0, bw, bh = cv2.boundingRect(cnt)
                if bw < 10 or bh < 10:
                    continue
                if area / float(bw * bh) < min_box_fill_ratio:
                    continue
                cv2.rectangle(p1_exclude, (x0, y0), (x0 + bw, y0 + bh), 255, -1)

                # Exclude dark low-saturation hardware (e.g., parked robot arm)
                cm = np.zeros((h_img, w_img), dtype=np.uint8)
                cv2.drawContours(cm, [cnt], -1, 255, -1)
                dark_frac = float(np.mean((gray[cm > 0] < 80) & (hsv[..., 1][cm > 0] < 60)))
                if dark_frac > max_box_dark_frac:
                    continue
                if min_box_area_cm2 is not None and _contour_area_cm2(cnt, calib) < min_box_area_cm2:
                    continue

                u, v, box_bbox = _refine_open_box_cavity(gray, cnt, x0, y0, bw, bh)
                x_cm, y_cm = calib.px_to_arm_cm(u, v)
                # Respect physical work_area_cm bounds when configured
                wa = getattr(calib, "work_area_cm", None)
                if wa is not None and len(wa) == 4:
                    if not (wa[0] <= x_cm <= wa[1] and wa[2] <= y_cm <= wa[3]):
                        continue
                # Exclude the robot arm's own base / parked zone right in front of origin
                # when using homography calibration (pad sits in front of arm base, y > 12 cm).
                if getattr(calib, "transform", "linear") == "homography" and -18.0 <= x_cm <= 18.0 and y_cm < 12.0:
                    continue
                boxes.append(
                    {
                        "id": 0,
                        "px": [round(u, 2), round(v, 2)],
                        "arm_cm": [round(x_cm, 3), round(y_cm, 3)],
                        "bbox_px": box_bbox,
                    }
                )

            # Pass 2: subtle light/white boxes on bright desk (illumination/vignette-invariant)
            rem_outside = cv2.bitwise_and(
                outside_mask,
                cv2.bitwise_not(cv2.dilate(p1_exclude, np.ones((15, 15), np.uint8))),
            )
            rem_eroded = cv2.erode(
                rem_outside,
                np.ones((7, 7), np.uint8),
                borderType=cv2.BORDER_CONSTANT,
                borderValue=0,
            )
            valid_f = (rem_outside > 0).astype(np.float32)
            gray_f = gray.astype(np.float32)
            local_num = cv2.GaussianBlur(gray_f * valid_f, (0, 0), sigmaX=65.0)
            local_den = cv2.GaussianBlur(valid_f, (0, 0), sigmaX=65.0)
            local_bg = local_num / np.maximum(local_den, 1e-4)
            local_dark = local_bg - gray_f

            p2_fg = (
                (local_dark >= subtle_box_diff_min)
                & (gray >= subtle_box_gray_min)
                & (rem_eroded > 0)
            ).astype(np.uint8) * 255
            p2_fg = cv2.morphologyEx(p2_fg, cv2.MORPH_CLOSE, np.ones((31, 31), np.uint8))
            p2_fg = cv2.morphologyEx(p2_fg, cv2.MORPH_OPEN, np.ones((15, 15), np.uint8))
            p2_cnts, _ = cv2.findContours(p2_fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in p2_cnts:
                area = cv2.contourArea(cnt)
                if area < min_subtle_box_area_px or area > max_box_area_ratio * roi_area:
                    continue
                x0, y0, bw, bh = cv2.boundingRect(cnt)
                if bw < 20 or bh < 20:
                    continue
                if area / float(bw * bh) < min_box_fill_ratio:
                    continue
                # Reject dark/colored wires whose shadow halo triggered subtle-box Pass 2
                if float(np.min(gray[y0 : y0 + bh, x0 : x0 + bw])) < subtle_box_gray_min:
                    continue
                if min_box_area_cm2 is not None and _contour_area_cm2(cnt, calib) < min_box_area_cm2:
                    continue
                u, v, box_bbox = _refine_open_box_cavity(gray, cnt, x0, y0, bw, bh)
                x_cm, y_cm = calib.px_to_arm_cm(u, v)
                # Respect physical work_area_cm bounds when configured
                wa = getattr(calib, "work_area_cm", None)
                if wa is not None and len(wa) == 4:
                    if not (wa[0] <= x_cm <= wa[1] and wa[2] <= y_cm <= wa[3]):
                        continue
                # Exclude the robot arm's own base / parked zone right in front of origin
                # when using homography calibration (pad sits in front of arm base, y > 12 cm).
                if getattr(calib, "transform", "linear") == "homography" and -18.0 <= x_cm <= 18.0 and y_cm < 12.0:
                    continue
                boxes.append(
                    {
                        "id": 0,
                        "px": [round(u, 2), round(v, 2)],
                        "arm_cm": [round(x_cm, 3), round(y_cm, 3)],
                        "bbox_px": box_bbox,
                    }
                )

    # 4. Row-major numbering (left-to-right, top-to-bottom)
    effective_sort = (
        ("arm" if getattr(calib, "transform", "linear") == "homography" else "px")
        if sort_by == "auto"
        else sort_by
    )
    if effective_sort == "arm":
        parts = sort_row_major_arm(parts, row_tol_cm=row_tol_cm)
        boxes = sort_row_major_arm(boxes, row_tol_cm=row_tol_cm)
    elif effective_sort == "px":
        parts = sort_row_major(parts, row_tol_px=row_tol_px, height_key="size_px", height_index=1)
        boxes = sort_row_major(boxes, row_tol_px=row_tol_px, height_key="bbox_px", height_index=3)
    else:
        raise ValueError(f"sort_by must be 'auto', 'px', or 'arm'; got {sort_by!r}")

    # 5. Parity assignment (odd -> odd, even -> even)
    assignments = assign_parts_to_boxes(parts, boxes)

    return {
        "parts": parts,
        "boxes": boxes,
        "assignments": assignments,
        "dark_area_bbox_px": dark_bbox,
    }


def draw_debug(
    img,
    scene: dict[str, Any],
    out_path: str | os.PathLike[str] | None = None,
):
    """Draw dark region, numbered parts (P1..), numbered boxes (B1..), and pairing arrows."""
    import cv2

    vis = img.copy()

    # Dark work area
    dx, dy, dw, dh = scene["dark_area_bbox_px"]
    cv2.rectangle(vis, (dx, dy), (dx + dw, dy + dh), (0, 255, 255), 2)
    cv2.putText(
        vis,
        "DARK AREA",
        (dx + 6, max(20, dy - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2,
    )

    boxes_by_id = {b["id"]: b for b in scene["boxes"]}

    # Boxes (B1..)
    for b in scene["boxes"]:
        bx, by, bw, bh = b["bbox_px"]
        bu, bv = int(round(b["px"][0])), int(round(b["px"][1]))
        color = (255, 180, 0) if b["id"] % 2 == 1 else (0, 200, 120)
        cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), color, 2)
        cv2.circle(vis, (bu, bv), 4, color, -1)
        label = f"B{b['id']} ({b['arm_cm'][0]:.1f},{b['arm_cm'][1]:.1f})"
        cv2.putText(
            vis,
            label,
            (bx + 4, max(18, by - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )

    # Parts (P1..) and pairing arrows
    for p in scene["parts"]:
        pu, pv = int(round(p["px"][0])), int(round(p["px"][1]))
        pw, ph = int(round(p["size_px"][0])), int(round(p["size_px"][1]))
        px0, py0 = pu - pw // 2, pv - ph // 2
        color = (0, 140, 255) if p["id"] % 2 == 1 else (255, 80, 200)
        cv2.rectangle(vis, (px0, py0), (px0 + pw, py0 + ph), color, 2)
        cv2.drawMarker(vis, (pu, pv), color, cv2.MARKER_CROSS, 14, 2)
        label = f"P{p['id']} {p['len_x_cm']:.1f}x{p['len_y_cm']:.1f}cm"
        cv2.putText(
            vis,
            label,
            (px0, max(18, py0 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            2,
        )

        bid = p.get("box_id")
        if bid is not None and bid in boxes_by_id:
            target = boxes_by_id[bid]
            tu, tv = int(round(target["px"][0])), int(round(target["px"][1]))
            cv2.arrowedLine(vis, (pu, pv), (tu, tv), color, 2, tipLength=0.04)

    if out_path is not None:
        out = Path(out_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), vis)
    return vis
