# `edge/pipeline` — Panthera-HT + PineaCAM Pick-and-Place Pipeline

End-to-end overhead vision, orthographic linear calibration, X-aligned grasp IK, and pick-and-place work cycle for the **Panthera-HT** 6-DOF arm + **PineaCAM** workcell.

## Modules

| File | Responsibility |
|---|---|
| `camera.py` | Still frame capture via `edge/pineacam/grab.sh` (`grab_frame`) and OpenCV loading (`load_frame`). |
| `calibrate.py` | Orthographic linear pixel ↔ arm-base XY calibration (`x_cm = sx * u + c_x`, `y_cm = sy * v + c_y`) with single-point and two-point CLI modes; saves/loads `calib.json`. |
| `vision.py` | Single-frame scene detection (`detect_scene`, `draw_debug`): dark work area segmentation, workpieces inside dark area, boxes outside dark area, row-major (left-to-right, top-to-bottom, 1-based) numbering, and parity assignment (odd → odd, even → even). |
| `gripper.py` | J7 gripper width ↔ radian conversion using `edge/panthera/gripper.json` (max opening `8.0 cm`), pre-computed contraction plan (`shrink_cm = 8.0 - len_x_cm`), and gentle torque-limited `GripperController`. |
| `arm.py` | Reuses `edge/panthera/kinematics.py` (`fk`, `ik_position`, `gravity_torque`). Aligns gripper jaw closing axis (tool `y`) with arm base X axis via `j6_align_x`, validates table clearance and gravity torque ratio (`<= 0.85`), and plans named waypoints (`above_part`, `grasp`, `lift`, `above_box`, `drop`, `home`). |
| `run_cycle.py` | Full work cycle CLI: home → snap → detect → pre-compute gripper shrink → validate trajectory → pick → place → home. |
| `safe_rest.py` | Safe staged slow fold to `REST_Q` (`[0, 0, 0, 0, 0, 0]`) + soft torque ramp-down + motor `stop()` before power-off (prevents arm drop). |
| `tests/test_pipeline.py` | Automated unit + synthetic OpenCV end-to-end tests. |

## Coordinate & Grasping Conventions

- **Orthographic camera**: PineaCAM is mounted overhead; image horizontal `u` (long edge) is parallel to the arm-base **X** axis, and vertical `v` is parallel to **Y** (`flip_y=True` by default since `v` grows downward).
- **Scene layout**: Workpieces sit **inside** the dark work pad; destination boxes sit **outside** the dark pad on the lighter desk.
- **Numbering & pairing**: Both parts and boxes are numbered `1..N` left-to-right, top-to-bottom. Odd parts (`1, 3, ...`) are assigned to odd boxes (`1, 3, ...`); even parts (`2, 4, ...`) to even boxes (`2, 4, ...`).
- **Gripper**: Before moving, contraction is pre-computed as `shrink_cm = clamp(8.0 - len_x_cm, 0.0, 8.0)` and `target_open_cm = clamp(8.0 - shrink_cm - grip_margin_cm, 0.0, 8.0)`. During grasp, `j6_align_x` aligns the jaw closing direction with the arm X axis so jaws close across `len_x_cm`.

## 1. Calibrate (`calibrate.py`)

Run from the repo root. Calibration writes `edge/pipeline/calib.json` by default.

### Two-point calibration (recommended, no ruler needed)
Touch two diagonally separated points `P1`, `P2` with the arm tip (reads `q1..q6` via Panthera SDK + FK) while PineaCAM captures the calibration marker:
```bash
python -m edge.pipeline.calibrate --mode two-point --cam-ip 10.30.246.196 --out edge/pipeline/calib.json
```

### Single-point calibration (with known `cm/px` or marker size)
```bash
python -m edge.pipeline.calibrate --mode single --cm-per-px 0.035 --cam-ip 10.30.246.196 --out edge/pipeline/calib.json
# Or using a marker of known physical size W,H (cm):
python -m edge.pipeline.calibrate --mode single --marker-cm 4.0,4.0 --cam-ip 10.30.246.196 --out edge/pipeline/calib.json
```

### One-point homography calibration (recommended — touch ONLY 1 point!)
Touch **1 point** (default: dark pad bottom-left corner `BL`, or `--anchor center`) to capture `(x0, y0, z_table_cm)` from the arm SDK; combined with the known dark pad size (`--pad-cm 35.5,24.0`) and 1 overhead photo, this automatically builds a full 3×3 homography that handles arbitrary camera orientation (`--cam-orientation 0|90|180|270`) and tilted views:
```bash
.venv/bin/python -m edge.pipeline.calibrate --mode single \
  --cam-ip 10.87.245.196 \
  --anchor BL \
  --pad-cm 35.5,24.0 \
  --cam-orientation 180 \
  --work-area-cm=-24,42,5,46 \
  --out edge/pipeline/calib.json
```

### Four-point homography calibration (optional, if pad dimensions are unknown)
Touch the 4 corners of the dark pad (`BL, BR, TR, TL`) once to compute a 3×3 projective transform (`H_px_to_arm`) and store `pad_arm_corners_cm` + physical `work_area_cm`:
```bash
.venv/bin/python -m edge.pipeline.calibrate --mode four-point \
  --cam-ip 10.87.245.196 \
  --cam-orientation 180 \
  --work-area-cm=-24,42,5,46 \
  --out edge/pipeline/calib.json
```

### Touch-free recalibration after moving the camera (`--mode reproject`)
If the arm and dark pad have not moved (only the camera tripod moved to the opposite table or got bumped), recalibrate from a single photo with **zero arm touching** (reuses saved `pad_arm_corners_cm` from `--ref-calib` or `edge/panthera/calib_points.json`):
```bash
.venv/bin/python -m edge.pipeline.calibrate --mode reproject \
  --cam-ip 10.87.245.196 \
  --cam-orientation 180 \
  --work-area-cm=-24,42,5,46 \
  --out edge/pipeline/calib.json
```
With a `homography` calibration, `detect_scene` automatically:
- Projects `work_area_cm` into a camera-view pixel ROI (`work_roi_px`),
- Measures `len_x_cm` directly in the arm-base XY plane (invariant to camera rotation/tilt), and
- Numbers parts and boxes in camera-invariant arm-base coordinates (`--sort-by auto` -> `arm`).

### Offline calibration (no hardware)
```bash
python -m edge.pipeline.calibrate --mode two-point \
  --arm-cm1 10,8,-6 --px1 200,100 \
  --arm-cm2 30,-8,-6 --px2 700,500 \
  --out edge/pipeline/calib.json
```

## 2. Dry-Run (`run_cycle.py --dry-run`)

Validates scene detection, odd/even pairing, gripper contraction plan, J6 X-alignment, table clearance, and gravity torque ratios without connecting to or moving the arm:

```bash
python -m edge.pipeline.run_cycle \
  --dry-run \
  --img path/to/overhead.jpg \
  --calib edge/pipeline/calib.json \
  --debug-out /tmp/scene_debug.png \
  --all
```

Inspect `/tmp/scene_debug.png` to verify the dark area bounding box, `P1..Pn` labels, `B1..Bm` labels, and pairing arrows before enabling hardware.

## 3. Real Hardware Work Cycle (`run_cycle.py`)

Ensure the CAN bus is up, the workspace is clear, and `edge/pipeline/calib.json` is up to date.

```bash
# Process the first assigned part:
python -m edge.pipeline.run_cycle --calib edge/pipeline/calib.json --debug-out /tmp/cycle_debug.png

# Process a specific part ID (1-based):
python -m edge.pipeline.run_cycle --calib edge/pipeline/calib.json --part-id 2

# Process all assigned parts sequentially:
python -m edge.pipeline.run_cycle --calib edge/pipeline/calib.json --all --grip-margin 0.3 --speed 0.3
```

**Cycle sequence**:
1. Connect to Panthera-HT (`IDs 1..6` + gripper `ID 7`) and park at `HOME_Q` out of camera view.
2. Grab one overhead photo from PineaCAM (`--cam-ip`, default `10.30.246.196`).
3. Detect parts, boxes, and odd/even assignments (`detect_scene`).
4. Pre-compute gripper contraction (`shrink_cm = 8 - len_x_cm`) and validate all 6 waypoints (`above_part`, `grasp`, `lift`, `above_box`, `drop`, `home`). Aborts before moving if any clearance or torque check fails.
5. Open gripper → move above part (J6 aligned to X) → descend → close gripper gently (`--squeeze`, `--hold`) → lift → move above assigned box → open gripper → return to `HOME_Q`.
6. Pressing `Ctrl+C` commands the arm to hold its current measured pose safely.

## 4. Safe Retract & Power-Off (`safe_rest.py`)

**Never cut power or call `set_stop()` directly while the arm is lifted (including at `HOME_Q`).** When finishing a session or before unplugging power, always run:

```bash
.venv/bin/python -u -m edge.pipeline.safe_rest            # staged slow fold to REST_Q + soft torque ramp-down + stop
.venv/bin/python -u -m edge.pipeline.safe_rest --keep-j1  # fold in place without rotating J1
```

Or call `safe_rest_arm()` / `ctrl.safe_fold_and_release()` from Python.

## 5. Running Automated Tests

```bash
# With a Python environment that has numpy and opencv-python(-headless):
python -m unittest discover -s edge/pipeline/tests -v

# Or via uv (offline if packages are cached):
uv run --offline --with numpy --with opencv-python-headless python -m unittest discover -s edge/pipeline/tests -v
```
