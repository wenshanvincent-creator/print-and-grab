"""Comprehensive automated tests for the `edge/pipeline/` refactor.

Covers:
  1. Orthographic linear pixel <-> arm-base XY calibration (single-point, two-point, CLI).
  2. Single-frame vision: dark-area segmentation, parts inside / boxes outside,
     row-major left-to-right top-to-bottom 1-based numbering, odd->odd / even->even pairing,
     and debug overlay rendering.
  3. Gripper width/radian conversion and pre-computed contraction plan (`shrink_cm = 8 - len_x_cm`).
  4. Arm kinematics: `j6_align_x` alignment (`|dot(tool_y_xy, [1, 0])| > 0.99`),
     `solve_grasp_pose`, and `plan_pick_place_trajectory` safety checks.
  5. Full end-to-end `run_cycle.py --dry-run --img <synthetic> --calib <temp>` execution.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[3]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from edge.panthera.kinematics import fk
from edge.pipeline.arm import (
    HOME_Q,
    MAX_TORQUE_RATIO,
    j6_align_x,
    plan_pick_place_trajectory,
    solve_grasp_pose,
    tool_y_x_alignment,
)
from edge.pipeline.calibrate import Calibration, main as calib_main
from edge.pipeline.gripper import (
    compute_gripper_plan,
    load_gripper_calib,
    rad_to_width_cm,
    width_cm_to_rad,
)
from edge.pipeline.run_cycle import run_cycle, select_targets
from edge.pipeline.vision import assign_parts_to_boxes, detect_scene, draw_debug, sort_row_major


def make_synthetic_scene(
    width: int = 1280,
    height: int = 720,
    include_second_box: bool = True,
):
    """Create a synthetic overhead BGR image and matching Calibration.

    Geometry (chosen so all parts and boxes map to reachable Panthera-HT workspace):
      - Scale: 0.04 cm/px (so 1280x720 covers ~51.2 x 28.8 cm)
      - Image center (640, 360) -> arm (x=24.0 cm, y=0.0 cm), z_table=-6.0 cm
      - Dark pad: u in [390, 890] (w=500 -> 20 cm), v in [210, 510] (h=300 -> 12 cm)
      - 4 colored parts inside dark pad in 2x2 grid (slight v jitter within row tolerance):
          P1 (top-left):     center (540, 295), size 80x60 px -> 3.2x2.4 cm
          P2 (top-right):    center (740, 305), size 60x60 px -> 2.4x2.4 cm
          P3 (bottom-left):  center (540, 425), size 100x50 px -> 4.0x2.0 cm
          P4 (bottom-right): center (740, 435), size 70x70 px -> 2.8x2.8 cm
      - Boxes outside dark pad (on light desk):
          B1 (left):  center (240, 360), size 120x120 px -> arm (8.0? wait: let's keep in reachable X)
    """
    # Map image so X runs horizontally (u -> arm X in [10, 36] cm, center u=640 -> x=24 cm)
    # and Y runs vertically (v -> arm Y in [-14, 14] cm, flip_y=True, center v=360 -> y=0 cm).
    # Keep boxes at top/bottom or left/right well within Panthera-HT reach (r ~ 16..34 cm).
    calib = Calibration.from_single_point(
        u0=640.0,
        v0=360.0,
        x0_cm=24.0,
        y0_cm=0.0,
        z_table_cm=-6.0,
        cm_per_px=0.035,
        flip_x=False,
        flip_y=True,
    )

    # Light desk background
    img = np.full((height, width, 3), (225, 225, 225), dtype=np.uint8)

    # Dark pad in center: u in [460, 820] (360 px = 12.6 cm), v in [220, 500] (280 px = 9.8 cm)
    pad_x0, pad_y0, pad_w, pad_h = 460, 220, 360, 280
    cv2.rectangle(
        img,
        (pad_x0, pad_y0),
        (pad_x0 + pad_w, pad_y0 + pad_h),
        (30, 30, 30),
        -1,
    )

    # 4 colored workpieces inside dark pad (2 rows x 2 cols with slight v jitter)
    # (cx, cy, w, h, bgr)
    part_specs = [
        (560, 295, 80, 60, (40, 60, 230)),   # P1: red,   len_x = 80 * 0.035 = 2.80 cm
        (720, 303, 60, 60, (50, 210, 60)),   # P2: green, len_x = 60 * 0.035 = 2.10 cm
        (560, 425, 100, 50, (230, 160, 40)), # P3: cyan,  len_x = 100 * 0.035 = 3.50 cm
        (720, 433, 70, 70, (40, 220, 230)),  # P4: yellow,len_x = 70 * 0.035 = 2.45 cm
    ]
    for cx, cy, w, h, color in part_specs:
        x0, y0 = cx - w // 2, cy - h // 2
        cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), color, -1)

    # Boxes outside dark pad (top-left and top-right of pad, or left/right at reachable arm coords)
    # Top row outside pad: v=110 -> arm y = +8.75 cm;
    #   B1 at u=540 -> arm x = 20.5 cm, y = +8.75 cm (reachable!)
    #   B2 at u=740 -> arm x = 27.5 cm, y = +8.75 cm (reachable!)
    box_specs = [
        (540, 110, 110, 90, (110, 140, 175)),  # B1 (odd)
    ]
    if include_second_box:
        box_specs.append((740, 110, 110, 90, (175, 130, 110)))  # B2 (even)

    for cx, cy, w, h, color in box_specs:
        x0, y0 = cx - w // 2, cy - h // 2
        cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), color, -1)

    return img, calib, part_specs, box_specs, (pad_x0, pad_y0, pad_w, pad_h)


class TestCalibration(unittest.TestCase):
    def test_single_point_math_and_round_trip(self):
        calib = Calibration.from_single_point(
            u0=640.0,
            v0=360.0,
            x0_cm=25.0,
            y0_cm=2.0,
            z_table_cm=-5.5,
            cm_per_px=0.04,
            flip_x=False,
            flip_y=True,
        )
        self.assertAlmostEqual(calib.sx_cm_per_px, 0.04, places=9)
        self.assertAlmostEqual(calib.sy_cm_per_px, -0.04, places=9)
        self.assertAlmostEqual(calib.c_x_cm, 25.0 - 0.04 * 640.0, places=9)
        self.assertAlmostEqual(calib.c_y_cm, 2.0 - (-0.04) * 360.0, places=9)

        # Reference point maps back to exact (x0, y0)
        x0, y0 = calib.px_to_arm_cm(640.0, 360.0)
        self.assertAlmostEqual(x0, 25.0, places=9)
        self.assertAlmostEqual(y0, 2.0, places=9)

        # Arbitrary point round-trip
        for u, v in [(100.5, 200.25), (900.0, 650.0), (0.0, 0.0)]:
            x, y = calib.px_to_arm_cm(u, v)
            u_rt, v_rt = calib.arm_cm_to_px(x, y)
            self.assertAlmostEqual(u_rt, u, places=6)
            self.assertAlmostEqual(v_rt, v, places=6)

        lx, ly = calib.px_size_to_cm(100.0, 50.0)
        self.assertAlmostEqual(lx, 4.0, places=9)
        self.assertAlmostEqual(ly, 2.0, places=9)

    def test_two_point_math_and_save_load(self):
        p1_px, p1_arm = (200.0, 150.0), (12.0, 10.0, -6.0)
        p2_px, p2_arm = (1000.0, 550.0), (44.0, -6.0, -6.4)
        calib = Calibration.from_two_points(p1_px, p1_arm, p2_px, p2_arm)

        self.assertAlmostEqual(calib.sx_cm_per_px, 0.04, places=9)
        self.assertAlmostEqual(calib.sy_cm_per_px, -0.04, places=9)
        self.assertAlmostEqual(calib.z_table_cm, -6.2, places=9)

        for (u, v), (x_exp, y_exp, _) in [(p1_px, p1_arm), (p2_px, p2_arm)]:
            x, y = calib.px_to_arm_cm(u, v)
            self.assertAlmostEqual(x, x_exp, places=6)
            self.assertAlmostEqual(y, y_exp, places=6)
            u_rt, v_rt = calib.arm_cm_to_px(x, y)
            self.assertAlmostEqual(u_rt, u, places=6)
            self.assertAlmostEqual(v_rt, v, places=6)

        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "calib.json"
            calib.save(path)
            loaded = Calibration.load(path)
            self.assertEqual(loaded.to_dict(), calib.to_dict())

    def test_cli_offline_single_and_two_point(self):
        with tempfile.TemporaryDirectory() as td:
            out1 = Path(td) / "single.json"
            rc1 = calib_main(
                [
                    "--mode",
                    "single",
                    "--arm-cm",
                    "24,0,-6",
                    "--px",
                    "640,360",
                    "--cm-per-px",
                    "0.035",
                    "--out",
                    str(out1),
                ]
            )
            self.assertEqual(rc1, 0)
            c1 = Calibration.load(out1)
            self.assertAlmostEqual(c1.px_to_arm_cm(640, 360)[0], 24.0, places=6)
            self.assertAlmostEqual(c1.px_to_arm_cm(640, 360)[1], 0.0, places=6)

            out2 = Path(td) / "two_point.json"
            rc2 = calib_main(
                [
                    "--mode",
                    "two-point",
                    "--arm-cm1",
                    "10,8,-6",
                    "--px1",
                    "200,100",
                    "--arm-cm2",
                    "30,-8,-6",
                    "--px2",
                    "700,500",
                    "--out",
                    str(out2),
                ]
            )
            self.assertEqual(rc2, 0)
            c2 = Calibration.load(out2)
            self.assertAlmostEqual(c2.sx_cm_per_px, 0.04, places=6)
            self.assertAlmostEqual(c2.sy_cm_per_px, -0.04, places=6)


class TestVision(unittest.TestCase):
    def test_detect_scene_numbering_and_parity(self):
        img, calib, part_specs, box_specs, pad_bbox = make_synthetic_scene()
        scene = detect_scene(img, calib)

        # Dark area bbox close to synthetic pad
        dx, dy, dw, dh = scene["dark_area_bbox_px"]
        self.assertLess(abs(dx - pad_bbox[0]), 15)
        self.assertLess(abs(dy - pad_bbox[1]), 15)
        self.assertLess(abs(dw - pad_bbox[2]), 25)
        self.assertLess(abs(dh - pad_bbox[3]), 25)

        # 4 parts, 1-based row-major left-to-right top-to-bottom
        parts = scene["parts"]
        self.assertEqual(len(parts), 4)
        self.assertEqual([p["id"] for p in parts], [1, 2, 3, 4])

        # Verify spatial ordering matches (P1 top-left, P2 top-right, P3 bottom-left, P4 bottom-right)
        for p, (cx, cy, w, h, _) in zip(parts, part_specs):
            self.assertLess(abs(p["px"][0] - cx), 5.0)
            self.assertLess(abs(p["px"][1] - cy), 5.0)
            exp_lx, exp_ly = calib.px_size_to_cm(w, h)
            self.assertLess(abs(p["len_x_cm"] - exp_lx), 0.25)
            self.assertLess(abs(p["len_y_cm"] - exp_ly), 0.25)

        # 2 boxes, 1-based left-to-right
        boxes = scene["boxes"]
        self.assertEqual(len(boxes), 2)
        self.assertEqual([b["id"] for b in boxes], [1, 2])
        for b, (cx, cy, _, _, _) in zip(boxes, box_specs):
            self.assertLess(abs(b["px"][0] - cx), 5.0)
            self.assertLess(abs(b["px"][1] - cy), 5.0)

        # Parity assignment: odd -> odd (1), even -> even (2)
        self.assertEqual(
            scene["assignments"],
            [
                {"part_id": 1, "box_id": 1, "parity": "odd"},
                {"part_id": 2, "box_id": 2, "parity": "even"},
                {"part_id": 3, "box_id": 1, "parity": "odd"},
                {"part_id": 4, "box_id": 2, "parity": "even"},
            ],
        )
        self.assertEqual([p["box_id"] for p in parts], [1, 2, 1, 2])

        # Debug image rendering
        with tempfile.TemporaryDirectory() as td:
            dbg_path = Path(td) / "debug.png"
            vis = draw_debug(img, scene, out_path=dbg_path)
            self.assertEqual(vis.shape, img.shape)
            self.assertTrue(dbg_path.exists())
            self.assertGreater(dbg_path.stat().st_size, 1000)

    def test_parity_missing_even_box_sets_none(self):
        parts = [{"id": i} for i in range(1, 5)]
        boxes = [{"id": 1}]
        assignments = assign_parts_to_boxes(parts, boxes)
        self.assertEqual(
            assignments,
            [
                {"part_id": 1, "box_id": 1, "parity": "odd"},
                {"part_id": 2, "box_id": None, "parity": "even"},
                {"part_id": 3, "box_id": 1, "parity": "odd"},
                {"part_id": 4, "box_id": None, "parity": "even"},
            ],
        )


class TestGripper(unittest.TestCase):
    def test_width_rad_round_trip(self):
        cal = load_gripper_calib()
        self.assertAlmostEqual(width_cm_to_rad(0.0), cal["stall_minus"], places=6)
        self.assertAlmostEqual(width_cm_to_rad(8.0), cal["stall_plus"], places=6)
        for cm in [0.0, 1.5, 4.0, 6.25, 8.0]:
            rad = width_cm_to_rad(cm)
            self.assertAlmostEqual(rad_to_width_cm(rad), cm, places=6)

    def test_compute_gripper_plan_formula(self):
        plan = compute_gripper_plan(len_x_cm=3.0, grip_margin_cm=0.3, max_open_cm=8.0)
        self.assertAlmostEqual(plan["len_x_cm"], 3.0, places=6)
        self.assertAlmostEqual(plan["shrink_cm"], 5.0, places=6)
        self.assertAlmostEqual(plan["target_open_cm"], 2.7, places=6)
        self.assertAlmostEqual(plan["open_rad"], width_cm_to_rad(8.0), places=6)
        self.assertAlmostEqual(plan["target_rad"], width_cm_to_rad(2.7), places=6)

        # Clamping edge cases
        wide = compute_gripper_plan(len_x_cm=10.0, grip_margin_cm=0.0, max_open_cm=8.0)
        self.assertAlmostEqual(wide["shrink_cm"], 0.0, places=6)
        self.assertAlmostEqual(wide["target_open_cm"], 8.0, places=6)

        tiny = compute_gripper_plan(len_x_cm=0.1, grip_margin_cm=0.5, max_open_cm=8.0)
        self.assertAlmostEqual(tiny["shrink_cm"], 7.9, places=6)
        self.assertAlmostEqual(tiny["target_open_cm"], 0.0, places=6)


class TestArmKinematics(unittest.TestCase):
    def test_j6_align_x_and_solve_grasp_pose(self):
        targets_cm = [
            (24.0, 0.0, 5.0),
            (22.0, 8.0, 5.0),
            (22.0, -8.0, 5.0),
            (27.0, 4.0, 8.0),
        ]
        for x_cm, y_cm, z_cm in targets_cm:
            q = solve_grasp_pose(x_cm, y_cm, z_cm, seed=HOME_Q, align_x=True)
            pos_m, rot = fk(q)
            pos_cm = pos_m * 100.0
            err_cm = float(np.linalg.norm(pos_cm - np.array([x_cm, y_cm, z_cm])))
            self.assertLess(err_cm, 0.5, f"IK position error too large for {(x_cm, y_cm, z_cm)}: {err_cm}")

            y_xy = rot[:2, 1]
            align = abs(float(np.dot(y_xy / np.linalg.norm(y_xy), np.array([1.0, 0.0]))))
            self.assertGreater(align, 0.99, f"J6 X alignment failed for {(x_cm, y_cm, z_cm)}: {align}")
            self.assertAlmostEqual(align, tool_y_x_alignment(q), places=6)

            # Direct j6_align_x call on perturbed J6 recovers >0.99 alignment
            q_pert = q.copy()
            q_pert[5] = 0.0
            q_pert[5] = j6_align_x(q_pert)
            self.assertGreater(tool_y_x_alignment(q_pert), 0.99)

    def test_plan_pick_place_trajectory(self):
        traj = plan_pick_place_trajectory(
            part_cm=[22.0, 2.0],
            box_cm=[20.5, 8.75],
            z_table_cm=-6.0,
            start_q=HOME_Q,
        )
        self.assertEqual(
            traj["order"],
            ["above_part", "grasp", "lift", "above_box", "drop", "home"],
        )
        self.assertTrue(traj["ok"], f"Trajectory failed safety checks: {traj['checks']}")
        self.assertGreater(traj["x_alignment"], 0.99)
        for chk in traj["checks"]:
            self.assertTrue(chk["ok"], f"Check failed for {chk['name']}: {chk}")
            self.assertLessEqual(chk["torque_ratio"], MAX_TORQUE_RATIO)


class TestRunCycleEndToEnd(unittest.TestCase):
    def test_dry_run_cli_subprocess(self):
        img, calib, _, _, _ = make_synthetic_scene()
        with tempfile.TemporaryDirectory() as td:
            img_path = Path(td) / "synthetic.png"
            calib_path = Path(td) / "calib.json"
            dbg_path = Path(td) / "debug.png"
            cv2.imwrite(str(img_path), img)
            calib.save(calib_path)

            cmd = [
                sys.executable,
                "-m",
                "edge.pipeline.run_cycle",
                "--dry-run",
                "--img",
                str(img_path),
                "--calib",
                str(calib_path),
                "--debug-out",
                str(dbg_path),
                "--all",
            ]
            res = subprocess.run(
                cmd,
                cwd=str(_REPO_ROOT),
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
            self.assertEqual(
                res.returncode,
                0,
                f"run_cycle --dry-run failed (rc={res.returncode}):\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}",
            )
            self.assertTrue(dbg_path.exists())
            self.assertIn("detected 4 part(s), 2 box(es), 4 assignment(s)", res.stdout)
            self.assertIn("Target part #1", res.stdout)
            self.assertIn("-> box #1", res.stdout)
            self.assertIn("Target part #2", res.stdout)
            self.assertIn("-> box #2", res.stdout)

    def test_run_cycle_api_all_parts(self):
        img, calib, _, _, _ = make_synthetic_scene()
        with tempfile.TemporaryDirectory() as td:
            img_path = Path(td) / "synthetic.png"
            calib_path = Path(td) / "calib.json"
            cv2.imwrite(str(img_path), img)
            calib.save(calib_path)

            out = run_cycle(
                calib_path=str(calib_path),
                img_path=str(img_path),
                process_all=True,
                dry_run=True,
            )
            self.assertTrue(out["ok"])
            self.assertTrue(out["dry_run"])
            self.assertEqual(len(out["executed"]), 4)
            expected_pairs = [(1, 1), (2, 2), (3, 1), (4, 2)]
            for rec, (exp_p, exp_b) in zip(out["executed"], expected_pairs):
                self.assertEqual(rec["part_id"], exp_p)
                self.assertEqual(rec["box_id"], exp_b)
                self.assertTrue(rec["trajectory_ok"])
                self.assertGreater(rec["x_alignment"], 0.99)
                gp = rec["gripper_plan"]
                self.assertAlmostEqual(gp["shrink_cm"], 8.0 - gp["len_x_cm"], places=5)

    def test_select_targets_skips_unassigned_none_box_id(self):
        img, calib, _, _, _ = make_synthetic_scene(include_second_box=False)
        scene = detect_scene(img, calib)
        # Only box #1 (odd) exists -> parts 2 and 4 have box_id=None
        targets = select_targets(scene, process_all=True)
        self.assertEqual([(p["id"], b["id"]) for p, b in targets], [(1, 1), (3, 1)])


class TestHomographyAndMultiView(unittest.TestCase):
    def test_homography_four_point_roundtrip_and_persistence(self):
        # Tilted trapezoid in image space mapped to rectangular physical pad in arm-base cm
        px_corners = {
            "BL": [180.0, 420.0],
            "BR": [620.0, 410.0],
            "TR": [590.0, 120.0],
            "TL": [210.0, 130.0],
        }
        arm_corners = {
            "BL": [-19.0, 19.0, 0.1],
            "BR": [14.0, 19.0, 0.2],
            "TR": [14.0, 43.0, 0.15],
            "TL": [-19.0, 43.0, 0.05],
        }
        calib = Calibration.from_four_points(
            px_corners=px_corners,
            arm_corners_cm=arm_corners,
            work_area_cm=[-22.0, 35.0, 12.0, 45.0],
            cam_orientation_deg=180,
        )
        self.assertEqual(calib.transform, "homography")
        self.assertAlmostEqual(calib.z_table_cm, 0.125, places=6)

        for key in ("BL", "BR", "TR", "TL"):
            u, v = px_corners[key]
            x_exp, y_exp = arm_corners[key][:2]
            x_got, y_got = calib.px_to_arm_cm(u, v)
            self.assertAlmostEqual(x_got, x_exp, places=3)
            self.assertAlmostEqual(y_got, y_exp, places=3)
            u_back, v_back = calib.arm_cm_to_px(x_got, y_got)
            self.assertAlmostEqual(u_back, u, places=2)
            self.assertAlmostEqual(v_back, v, places=2)

        roi = calib.work_roi_px(1280, 720)
        self.assertIsNotNone(roi)
        assert roi is not None
        self.assertGreater(roi[2], 0)
        self.assertGreater(roi[3], 0)

        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "calib_h.json"
            calib.save(path)
            loaded = Calibration.load(path)
            self.assertEqual(loaded.transform, "homography")
            self.assertEqual(loaded.cam_orientation_deg, 180)
            self.assertEqual(loaded.work_area_cm, [-22.0, 35.0, 12.0, 45.0])
            x_l, y_l = loaded.px_to_arm_cm(400.0, 270.0)
            x_o, y_o = calib.px_to_arm_cm(400.0, 270.0)
            self.assertAlmostEqual(x_l, x_o, places=5)
            self.assertAlmostEqual(y_l, y_o, places=5)

    def _pad_arm_corners_from_synthetic(self, calib: Calibration, pad_bbox: tuple[int, int, int, int]):
        px0, py0, pw, ph = pad_bbox
        # Pixel coordinates of the 4 pad corners in the 0-deg synthetic image
        return {
            "TL": list(calib.px_to_arm_cm(px0, py0)),
            "TR": list(calib.px_to_arm_cm(px0 + pw - 1, py0)),
            "BR": list(calib.px_to_arm_cm(px0 + pw - 1, py0 + ph - 1)),
            "BL": list(calib.px_to_arm_cm(px0, py0 + ph - 1)),
        }

    def test_opposite_table_180_reproject_invariance(self):
        img_0, calib_lin, _, _, pad_bbox = make_synthetic_scene()
        ref_scene = detect_scene(img_0, calib_lin)
        pad_arm = self._pad_arm_corners_from_synthetic(calib_lin, pad_bbox)

        # Simulate moving camera to opposite side of table (180-deg rotation)
        img_180 = cv2.rotate(img_0, cv2.ROTATE_180)
        calib_180 = Calibration.recalibrate_from_image(
            img_180,
            pad_arm_corners_cm=pad_arm,
            z_table_cm=calib_lin.z_table_cm,
            cam_orientation_deg=180,
        )
        scene_180 = detect_scene(img_180, calib_180)  # sort_by="auto" -> "arm"

        self.assertEqual(len(scene_180["parts"]), len(ref_scene["parts"]))
        self.assertEqual(len(scene_180["boxes"]), len(ref_scene["boxes"]))
        self.assertEqual(scene_180["assignments"], ref_scene["assignments"])

        for p_ref, p_180 in zip(ref_scene["parts"], scene_180["parts"]):
            self.assertEqual(p_180["id"], p_ref["id"])
            self.assertEqual(p_180["box_id"], p_ref["box_id"])
            self.assertAlmostEqual(p_180["arm_cm"][0], p_ref["arm_cm"][0], delta=0.35)
            self.assertAlmostEqual(p_180["arm_cm"][1], p_ref["arm_cm"][1], delta=0.35)
            self.assertAlmostEqual(p_180["len_x_cm"], p_ref["len_x_cm"], delta=0.35)

        for b_ref, b_180 in zip(ref_scene["boxes"], scene_180["boxes"]):
            self.assertEqual(b_180["id"], b_ref["id"])
            self.assertAlmostEqual(b_180["arm_cm"][0], b_ref["arm_cm"][0], delta=0.5)
            self.assertAlmostEqual(b_180["arm_cm"][1], b_ref["arm_cm"][1], delta=0.5)

    def test_rotated_90_len_x_cm_physical_invariance(self):
        img_0, calib_lin, _, _, pad_bbox = make_synthetic_scene()
        ref_scene = detect_scene(img_0, calib_lin)
        pad_arm = self._pad_arm_corners_from_synthetic(calib_lin, pad_bbox)

        # Rotate camera 90 deg clockwise -> image u/v axes swap relative to arm X/Y
        img_90 = cv2.rotate(img_0, cv2.ROTATE_90_CLOCKWISE)
        calib_90 = Calibration.recalibrate_from_image(
            img_90,
            pad_arm_corners_cm=pad_arm,
            z_table_cm=calib_lin.z_table_cm,
            cam_orientation_deg=90,
        )
        scene_90 = detect_scene(img_90, calib_90)

        self.assertEqual(scene_90["assignments"], ref_scene["assignments"])
        for p_ref, p_90 in zip(ref_scene["parts"], scene_90["parts"]):
            self.assertEqual(p_90["id"], p_ref["id"])
            self.assertAlmostEqual(p_90["arm_cm"][0], p_ref["arm_cm"][0], delta=0.35)
            self.assertAlmostEqual(p_90["arm_cm"][1], p_ref["arm_cm"][1], delta=0.35)
            # Even with 90-deg camera rotation, len_x_cm still measures physical arm X extent
            self.assertAlmostEqual(p_90["len_x_cm"], p_ref["len_x_cm"], delta=0.35)

    def test_min_box_area_cm2_rejects_small_clutter(self):
        img, calib, _, _, _ = make_synthetic_scene()
        # Draw a small clutter spot (60x60 px = 3600 px > min_box_area_px=2500;
        # at 0.035 cm/px that is ~4.4 cm^2, while the synthetic boxes are ~14.7 cm^2).
        cv2.rectangle(img, (20, 400), (80, 460), (140, 140, 140), -1)
        scene_unfiltered = detect_scene(img, calib)
        self.assertEqual(len(scene_unfiltered["boxes"]), 3)
        scene_filtered = detect_scene(img, calib, min_box_area_cm2=8.0)
        self.assertEqual(len(scene_filtered["boxes"]), 2)

    def test_one_point_pad_homography_opposite_table_180(self):
        img_0, calib_lin, _, _, pad_bbox = make_synthetic_scene()
        ref_scene = detect_scene(img_0, calib_lin)
        pad_arm = self._pad_arm_corners_from_synthetic(calib_lin, pad_bbox)
        bl_x, bl_y = pad_arm["BL"]
        pad_w = pad_arm["BR"][0] - bl_x
        pad_h = pad_arm["TL"][1] - bl_y

        # Only 1 touched point (BL) + known pad size + 1 photo from opposite table (180 deg)
        img_180 = cv2.rotate(img_0, cv2.ROTATE_180)
        with tempfile.TemporaryDirectory() as td:
            img_path = Path(td) / "opp.png"
            out_path = Path(td) / "calib_1pt.json"
            cv2.imwrite(str(img_path), img_180)
            rc = calib_main(
                [
                    "--mode",
                    "single",
                    f"--arm-cm={bl_x:.4f},{bl_y:.4f},{calib_lin.z_table_cm:.4f}",
                    "--anchor",
                    "BL",
                    "--pad-cm",
                    f"{pad_w:.4f},{pad_h:.4f}",
                    "--cam-orientation",
                    "180",
                    "--img",
                    str(img_path),
                    "--out",
                    str(out_path),
                ]
            )
            self.assertEqual(rc, 0)
            calib_1pt = Calibration.load(out_path)
            self.assertEqual(calib_1pt.transform, "homography")
            self.assertAlmostEqual(calib_1pt.z_table_cm, calib_lin.z_table_cm, places=4)

            scene_180 = detect_scene(img_180, calib_1pt)
            self.assertEqual(scene_180["assignments"], ref_scene["assignments"])
            for p_ref, p_got in zip(ref_scene["parts"], scene_180["parts"]):
                self.assertAlmostEqual(p_got["arm_cm"][0], p_ref["arm_cm"][0], delta=0.35)
                self.assertAlmostEqual(p_got["arm_cm"][1], p_ref["arm_cm"][1], delta=0.35)
                self.assertAlmostEqual(p_got["len_x_cm"], p_ref["len_x_cm"], delta=0.35)

    def test_robot_handle_pinned_until_soft_release(self):
        from edge.pipeline.arm import ArmController, _PINNED_ROBOTS

        class _FakeMotor:
            def pos_vel_MAXtqe(self, *args, **kwargs):
                pass

            def stop(self):
                pass

        class _FakeRobot:
            def __init__(self):
                self.stopped = False

            def motor_send_cmd(self):
                pass

            def set_stop(self):
                self.stopped = True

        fake_robot = _FakeRobot()
        ctrl = ArmController()
        ctrl.robot = fake_robot
        ctrl.motors = {i: _FakeMotor() for i in range(1, 7)}
        _PINNED_ROBOTS.append(fake_robot)
        try:
            self.assertIn(fake_robot, _PINNED_ROBOTS)
            ctrl.soft_release(ramp_duration=0.02, steps=1)
            self.assertTrue(fake_robot.stopped)
            self.assertNotIn(fake_robot, _PINNED_ROBOTS)
        finally:
            if fake_robot in _PINNED_ROBOTS:
                _PINNED_ROBOTS.remove(fake_robot)


if __name__ == "__main__":
    unittest.main()
