"""PrintDock Live Control Console & One-Click 4-Point Calibration Web UI.

Usage:
    .venv/bin/python -u -m edge.pipeline.calib_web --port 8765
    # Then open http://localhost:8765 in browser
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

import cv2

from edge.pipeline.calibrate import (
    CORNER_ORDER,
    DEFAULT_CALIB_PATH,
    Calibration,
    detect_dark_pad_corners,
)
from edge.pipeline.vision import detect_scene, draw_debug

REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
GRAB_SH = os.path.join(REPO_ROOT, "edge", "pineacam", "grab.sh")
WORK_DIR = os.path.join(tempfile.gettempdir(), "printdock_calib_web")
os.makedirs(WORK_DIR, exist_ok=True)
RAW_IMG = os.path.join(WORK_DIR, "raw.jpg")
PREVIEW_IMG = os.path.join(WORK_DIR, "preview.jpg")
KEYFRAMES_DIR = os.path.join(WORK_DIR, "keyframes")
os.makedirs(KEYFRAMES_DIR, exist_ok=True)

STATE: dict[str, Any] = {
    "cam_ip": "10.87.245.196",
    "cam_orientation": 180,
    "work_area_cm": [-24.0, 42.0, 0.0, 46.0],
    "pad_px": {},
    "arm_cm": {},
    "has_raw": False,
    "has_preview": False,
    "img_size": [1280, 720],
    "last_calib": None,
    "last_scene": None,
}

RUN_LOCK = threading.Lock()
RUN_STATE: dict[str, Any] = {
    "running": False,
    "kind": "",
    "returncode": None,
    "log": "",
    "started_at": None,
    "finished_at": None,
    "proc": None,
}

# Preload existing RAW_IMG or /tmp/opposite_live.jpg if present.
for _seed_img in (RAW_IMG, "/tmp/opposite_live.jpg"):
    if os.path.exists(_seed_img):
        try:
            img0 = cv2.imread(_seed_img)
            if img0 is not None:
                if _seed_img != RAW_IMG:
                    cv2.imwrite(RAW_IMG, img0)
                STATE["has_raw"] = True
                STATE["img_size"] = [int(img0.shape[1]), int(img0.shape[0])]
                STATE["pad_px"] = detect_dark_pad_corners(img0, cam_orientation_deg=STATE["cam_orientation"])
                break
        except Exception:
            pass


def _read_arm_tip_subprocess() -> dict[str, Any]:
    """Read current Panthera-HT tip (x, y, z) cm in an isolated subprocess (read-only, no stop)."""
    code = (
        "import json, os, time\n"
        "from edge.panthera.arm_common import open_robot\n"
        "from edge.pipeline.calibrate import joints_to_tip_cm\n"
        "r, m = open_robot([1, 2, 3, 4, 5, 6])\n"
        "for _ in range(5):\n"
        "    r.send_get_motor_state_cmd(); time.sleep(0.03)\n"
        "q = [float(m[i].get_current_motor_state().position) for i in range(1, 7)]\n"
        "tip = list(joints_to_tip_cm(q))\n"
        "print('__JSON__' + json.dumps({'q': q, 'tip_cm': tip}), flush=True)\n"
        "os._exit(0)\n"
    )
    for attempt in range(2):
        res = subprocess.run(
            [sys.executable, "-u", "-c", code],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            timeout=25,
        )
        out = (res.stdout or "") + "\n" + (res.stderr or "")
        for line in out.splitlines():
            if line.startswith("__JSON__"):
                return json.loads(line[len("__JSON__") :])
        if "channel changed" in out and attempt == 0:
            continue
        raise RuntimeError(out.strip().splitlines()[-1] if out.strip() else f"SDK exited {res.returncode}")
    raise RuntimeError("Failed to read arm tip after channel rescan")


def _snap_and_detect(cam_ip: str, cam_orientation: int) -> dict[str, Any]:
    res = subprocess.run(
        ["sh", GRAB_SH, cam_ip, RAW_IMG, "1280", "720", "10"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        timeout=45,
    )
    if res.returncode != 0 or not os.path.exists(RAW_IMG):
        raise RuntimeError((res.stderr or res.stdout or "grab.sh failed").strip())
    img = cv2.imread(RAW_IMG)
    if img is None:
        raise RuntimeError("Failed to decode captured image")
    STATE["cam_ip"] = cam_ip
    STATE["cam_orientation"] = int(cam_orientation)
    STATE["has_raw"] = True
    STATE["img_size"] = [int(img.shape[1]), int(img.shape[0])]
    try:
        STATE["pad_px"] = detect_dark_pad_corners(img, cam_orientation_deg=int(cam_orientation))
    except Exception:
        pass
    return {"pad_px": STATE["pad_px"], "img_size": STATE["img_size"]}


def _compute_and_save(out_path: str, work_area_cm: list[float], cam_orientation: int) -> dict[str, Any]:
    if not STATE["has_raw"]:
        raise RuntimeError("请先点击「拍照并识别四角」获取画面")
    arm_pts = STATE["arm_cm"]
    px_pts = STATE["pad_px"]
    img = cv2.imread(RAW_IMG)
    if img is None:
        raise RuntimeError("无法读取已拍摄的图片")

    if all(k in arm_pts for k in CORNER_ORDER):
        if not all(k in px_pts for k in CORNER_ORDER):
            raise RuntimeError("缺少黑垫像素角点，请先拍照或手动点选")
        calib = Calibration.from_four_points(
            px_corners=px_pts,
            arm_corners_cm=arm_pts,
            work_area_cm=work_area_cm,
            cam_orientation_deg=cam_orientation,
        )
        mode_used = "four-point"
    elif len(arm_pts) >= 1:
        anchor = next(iter(arm_pts.keys()))
        calib = Calibration.from_one_point_pad(
            img,
            arm_pts[anchor],
            anchor=anchor,
            cam_orientation_deg=cam_orientation,
            work_area_cm=work_area_cm,
        )
        mode_used = f"one-point-pad ({anchor})"
    else:
        raise RuntimeError("请至少记录 1 个角点（推荐记录全部 4 个角点 BL/BR/TR/TL）")

    saved = calib.save(out_path)
    STATE["last_calib"] = calib.to_dict()
    STATE["work_area_cm"] = list(work_area_cm)

    roi = calib.work_roi_px(img.shape[1], img.shape[0], work_area_cm=work_area_cm)
    scene = detect_scene(img, calib, work_roi=roi, min_box_area_cm2=40.0)
    draw_debug(img, scene, PREVIEW_IMG)
    STATE["has_preview"] = True
    STATE["last_scene"] = scene
    return {
        "saved": saved,
        "mode": mode_used,
        "calib": calib.to_dict(),
        "parts_count": len(scene.get("parts", [])),
        "boxes_count": len(scene.get("boxes", [])),
        "assignments": scene.get("assignments", []),
    }


def _append_log(line: str) -> None:
    with RUN_LOCK:
        RUN_STATE["log"] += line
        if len(RUN_STATE["log"]) > 40000:
            RUN_STATE["log"] = RUN_STATE["log"][-30000:]


def _start_background_task(kind: str, worker_fn) -> None:
    with RUN_LOCK:
        if RUN_STATE["running"]:
            raise RuntimeError(f"已有任务正在运行 ({RUN_STATE['kind']})，请等待完成或先点击紧急停止")
        RUN_STATE["running"] = True
        RUN_STATE["kind"] = kind
        RUN_STATE["returncode"] = None
        RUN_STATE["log"] = f"=== 启动任务: {kind} ({time.strftime('%H:%M:%S')}) ===\n"
        RUN_STATE["started_at"] = time.time()
        RUN_STATE["finished_at"] = None
        RUN_STATE["proc"] = None

    def _runner():
        rc = 1
        try:
            rc = int(worker_fn())
        except Exception as e:
            _append_log(f"\n[ERROR] {e}\n")
            rc = 1
        finally:
            with RUN_LOCK:
                RUN_STATE["running"] = False
                RUN_STATE["returncode"] = rc
                RUN_STATE["finished_at"] = time.time()
                RUN_STATE["proc"] = None
            _append_log(f"\n=== 任务结束 (exit={rc}) ===\n")

    threading.Thread(target=_runner, daemon=True).start()


def _stream_subprocess(cmd: list[str]) -> int:
    _append_log("$ " + " ".join(cmd) + "\n")
    proc = subprocess.Popen(
        cmd,
        cwd=REPO_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    with RUN_LOCK:
        RUN_STATE["proc"] = proc
    assert proc.stdout is not None
    for line in proc.stdout:
        _append_log(line)
    rc = proc.wait()
    with RUN_LOCK:
        if RUN_STATE["proc"] is proc:
            RUN_STATE["proc"] = None
    return rc


def _launch_cycle(out_path: str, params: dict[str, Any]) -> None:
    dry_run = bool(params.get("dry_run", False))
    reuse_img = bool(params.get("reuse_img", False))
    safe_rest_exit = bool(params.get("safe_rest_on_exit", False))
    cam_ip = str(params.get("cam_ip", STATE["cam_ip"])).strip()
    cam_ori = int(params.get("cam_orientation", STATE["cam_orientation"]))
    wa = params.get("work_area_cm", STATE["work_area_cm"])
    wa_str = ",".join(str(float(v)) for v in wa)
    speed = float(params.get("speed", 0.20))
    grasp_z = float(params.get("grasp_z", 1.8))
    lift_z = float(params.get("lift_z", 16.0))
    grip_margin = float(params.get("grip_margin", 1.3))
    offset_xy = str(params.get("offset_xy", "4,0")).strip() or "0,0"
    snap_keyframes = bool(params.get("snap_keyframes", False))
    part_id = params.get("part_id")

    kind = "dry-run 预检" if dry_run else "真机完整循环"

    def _worker() -> int:
        # Clear previous keyframes before a live run
        if not dry_run and os.path.isdir(KEYFRAMES_DIR):
            for fn in os.listdir(KEYFRAMES_DIR):
                if fn.endswith(".jpg"):
                    try:
                        os.remove(os.path.join(KEYFRAMES_DIR, fn))
                    except Exception:
                        pass

        # Step A: If not reusing current image, grab fresh photo in standalone shell step BEFORE SDK connect
        if not reuse_img:
            _append_log(f"[1/2] 正在通过松果 CAM ({cam_ip}) 拍摄最新画面...\n")
            rc_snap = _stream_subprocess(["sh", GRAB_SH, cam_ip, RAW_IMG, "1280", "720", "10"])
            if rc_snap != 0 or not os.path.exists(RAW_IMG):
                _append_log("拍照失败！请检查松果 CAM 网络或勾选「直接用当前画面」。\n")
                return rc_snap or 1
            STATE["has_raw"] = True
            STATE["cam_ip"] = cam_ip
            STATE["cam_orientation"] = cam_ori
        elif not os.path.exists(RAW_IMG):
            _append_log("当前没有已拍摄的画面，请先拍照或取消勾选「直接用当前画面」。\n")
            return 1

        # Step B: Run run_cycle.py (auto-retry once if CAN channel changed after USB replug)
        cmd = [
            sys.executable, "-u", "-m", "edge.pipeline.run_cycle",
            "--img", RAW_IMG,
            "--cam-ip", cam_ip,
            "--calib", out_path,
            f"--work-area-cm={wa_str}",
            "--min-box-area-cm2", "40",
            "--speed", str(speed),
            "--grasp-z", str(grasp_z),
            "--lift-z", str(lift_z),
            "--grip-margin", str(grip_margin),
            f"--offset-xy={offset_xy}",
            "--debug-out", PREVIEW_IMG,
        ]
        if snap_keyframes and not dry_run:
            cmd += ["--keyframes-dir", KEYFRAMES_DIR]
        if part_id:
            cmd += ["--part-id", str(int(part_id))]
        else:
            cmd += ["--all"]
        if dry_run:
            cmd += ["--dry-run"]
        if safe_rest_exit and not dry_run:
            cmd += ["--rest"]

        _append_log("[2/2] 启动分拣流水线...\n")
        rc = _stream_subprocess(cmd)
        if rc == 6 and not dry_run:
            _append_log("检测到 CAN 通道变更，自动重试一次...\n")
            rc = _stream_subprocess(cmd)
        if os.path.exists(PREVIEW_IMG):
            STATE["has_preview"] = True
        return rc

    _start_background_task(kind, _worker)


def _launch_safe_rest() -> None:
    def _worker() -> int:
        cmd = [sys.executable, "-u", "-m", "edge.pipeline.safe_rest"]
        rc = _stream_subprocess(cmd)
        if rc == 6:
            _append_log("检测到 CAN 通道变更，自动重试 safe_rest...\n")
            rc = _stream_subprocess(cmd)
        return rc

    _start_background_task("安全折叠释放 (safe_rest)", _worker)


def _launch_home() -> None:
    def _worker() -> int:
        code = (
            "import os\n"
            "from edge.pipeline.arm import ArmController\n"
            "c = ArmController(speed=0.20).connect(include_gripper=True)\n"
            "c.home(speed=0.20)\n"
            "c.command(c.cur + c.bias)\n"
            "print('HOMED_OK (holding at HOME_Q)', flush=True)\n"
            "os._exit(0)\n"
        )
        cmd = [sys.executable, "-u", "-c", code]
        rc = _stream_subprocess(cmd)
        if rc == 6:
            _append_log("检测到 CAN 通道变更，自动重试复位...\n")
            rc = _stream_subprocess(cmd)
        return rc

    _start_background_task("复位到 HOME_Q", _worker)


HTML_PAGE = r"""<!doctype html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PrintDock 真机控制台 & 一键标定台</title>
<style>
  :root { --bg:#0d1520; --card:#162232; --border:#26384f; --ink:#eaf2f8; --muted:#8fa6bd; --accent:#38bdf8; --ok:#22c55e; --warn:#f59e0b; --err:#ef4444; }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--ink); font:14px/1.5 -apple-system,BlinkMacSystemFont,sans-serif; padding:16px; }
  h1 { margin:0 0 2px; font-size:21px; }
  .sub { color:var(--muted); font-size:13px; margin-bottom:12px; }
  .layout { display:grid; grid-template-columns: 430px 1fr; gap:14px; max-width:1420px; margin:0 auto; }
  @media (max-width: 980px) { .layout { grid-template-columns: 1fr; } }
  .card { background:var(--card); border:1px solid var(--border); border-radius:12px; padding:13px; margin-bottom:12px; }
  .card h2 { margin:0 0 9px; font-size:15px; color:var(--accent); display:flex; align-items:center; justify-content:space-between; }
  .row { display:flex; gap:8px; align-items:center; flex-wrap:wrap; margin-bottom:8px; }
  label { font-size:12px; color:var(--muted); }
  input, select { background:#0d1520; color:var(--ink); border:1px solid var(--border); border-radius:7px; padding:5px 7px; font-size:13px; }
  button { cursor:pointer; border:none; border-radius:8px; padding:8px 13px; font-weight:600; font-size:13px; color:#06101a; background:var(--accent); transition:opacity .15s; }
  button:hover { opacity:.9; }
  button:disabled { opacity:.45; cursor:wait; }
  button.secondary { background:#26384f; color:var(--ink); }
  button.ok { background:var(--ok); color:#04150a; }
  button.warn { background:var(--warn); color:#1a1000; }
  button.danger { background:var(--err); color:#fff; }
  .big-actions { display:grid; grid-template-columns:1fr 1fr; gap:8px; margin:8px 0; }
  .big-actions button { padding:11px 10px; font-size:14px; }
  .pad-grid { display:grid; grid-template-columns:1fr 1fr; gap:8px; margin:8px 0; }
  .corner-btn { padding:12px 8px; font-size:14px; border-radius:9px; background:#1e2f44; color:var(--ink); border:2px solid var(--border); text-align:center; }
  .corner-btn.recorded { background:#113624; border-color:var(--ok); color:#bbf7d0; }
  .corner-btn.next { border-color:var(--accent); }
  .corner-btn small { display:block; font-size:11px; font-weight:400; color:var(--muted); margin-top:3px; font-variant-numeric:tabular-nums; }
  .corner-btn.recorded small { color:#86efac; }
  .logbox { font-family:ui-monospace,SFMono-Regular,Menlo,monospace; font-size:12px; line-height:1.45; padding:9px; border-radius:8px; background:#080e16; border:1px solid var(--border); height:230px; overflow-y:auto; white-space:pre-wrap; word-break:break-all; color:#cbd5e1; }
  .badge { font-size:11px; padding:2px 8px; border-radius:99px; background:#26384f; color:var(--muted); }
  .badge.run { background:#0c4a6e; color:#7dd3fc; }
  .badge.ok { background:#14532d; color:#86efac; }
  .badge.err { background:#7f1d1d; color:#fca5a5; }
  .canvas-wrap { position:relative; width:100%; background:#000; border-radius:10px; overflow:hidden; }
  canvas { display:block; width:100%; height:auto; cursor:crosshair; }
  .tabs { display:flex; gap:8px; margin-bottom:8px; align-items:center; flex-wrap:wrap; }
  .tabs button.active { background:var(--accent); color:#06101a; }
  .hint { font-size:12px; color:var(--muted); margin-top:4px; }
  details summary { cursor:pointer; color:var(--accent); font-weight:600; font-size:14px; user-select:none; }
</style>
</head>
<body>
<div style="max-width:1420px;margin:0 auto">
  <h1>PrintDock 真机控制台 & 一键标定台</h1>
  <div class="sub">左侧一键拍照、预检、启动真机分拣循环或安全折叠释放；右侧实时查看画面与识别叠加图（盒子尽量紧贴黑垫右侧，中心 x ≤ 36 cm）。</div>
</div>

<div class="layout">
  <div>
    <div class="card">
      <h2>
        <span>🚀 真机运行控制</span>
        <span class="badge" id="run_badge">空闲</span>
      </h2>
      <div class="row">
        <label>松果 IP</label>
        <input id="cam_ip" value="10.87.245.196" style="width:125px">
        <label>工作区 (cm)</label>
        <input id="work_area" value="-24,42,0,46" style="width:135px">
      </div>
      <div class="row">
        <label>速度</label><input id="speed" value="0.20" style="width:48px">
        <label>下探z</label><input id="grasp_z" value="1.8" style="width:42px">
        <label>抬起z</label><input id="lift_z" value="16" style="width:42px">
        <label>夹紧余量</label><input id="grip_margin" value="1.3" style="width:42px">
      </div>
      <div class="row">
        <label>XY补偿(cm,向右+X,向前+Y)</label><input id="offset_xy" value="4,0" style="width:68px">
        <label style="display:flex;align-items:center;gap:4px;color:var(--ink)">
          <input type="checkbox" id="snap_keyframes"> 关键节点拍照
        </label>
      </div>
      <div class="row">
        <label style="display:flex;align-items:center;gap:4px;color:var(--ink)">
          <input type="checkbox" id="reuse_img"> 直接用当前画面（不重拍）
        </label>
        <label style="display:flex;align-items:center;gap:4px;color:var(--ink)">
          <input type="checkbox" id="safe_rest_exit"> 跑完自动安全折叠
        </label>
      </div>
      <div class="big-actions">
        <button class="secondary" id="btn_dry" onclick="startCycle(true)">🔍 预检 (Dry-Run)</button>
        <button class="ok" id="btn_run" onclick="startCycle(false)">🚀 启动真机完整循环</button>
        <button class="secondary" id="btn_home" onclick="doHome()">⬆️ 复位到 HOME_Q</button>
        <button class="warn" id="btn_rest" onclick="doSafeRest()">📦 安全折叠释放</button>
      </div>
      <div class="row" style="margin-bottom:0">
        <button class="danger" style="width:100%" id="btn_stop" onclick="doStop()">🛑 紧急停止当前动作（保持姿态，不跌落）</button>
      </div>
    </div>

    <div class="card">
      <h2>实时运行日志</h2>
      <div class="logbox" id="logbox">就绪。点「🔍 预检 (Dry-Run)」确认识别与轨迹 OK，再点「🚀 启动真机完整循环」。</div>
    </div>

    <div class="card">
      <details>
        <summary>📐 一键 4 点标定（已标好可折叠，需重标再展开）</summary>
        <div style="margin-top:10px">
          <div class="row">
            <label>相机朝向</label>
            <select id="cam_ori">
              <option value="0">0°</option>
              <option value="90">90°</option>
              <option value="180" selected>180° (对面)</option>
              <option value="270">270°</option>
            </select>
            <button id="btn_snap" onclick="doSnap()">仅拍照并找四角</button>
            <button class="secondary" onclick="doClear()">清空角点</button>
          </div>
          <div class="pad-grid">
            <button class="corner-btn" id="btn_TL" onclick="recordCorner('TL')">TL 左上<small id="lbl_TL">未记录</small></button>
            <button class="corner-btn" id="btn_TR" onclick="recordCorner('TR')">TR 右上<small id="lbl_TR">未记录</small></button>
            <button class="corner-btn next" id="btn_BL" onclick="recordCorner('BL')">BL 左下<small id="lbl_BL">未记录</small></button>
            <button class="corner-btn" id="btn_BR" onclick="recordCorner('BR')">BR 右下<small id="lbl_BR">未记录</small></button>
          </div>
          <button class="ok" style="width:100%" id="btn_save" onclick="doSave()">保存 4 点标定到 calib.json</button>
        </div>
      </details>
    </div>
  </div>

  <div class="card">
    <div class="tabs">
      <button id="tab_preview" class="active" onclick="setView('preview')">识别预览 (工件 → 盒子)</button>
      <button id="tab_raw" class="secondary" onclick="setView('raw')">原始画面 (含黑垫四角)</button>
      <button class="secondary" onclick="doSnap()">📷 刷新拍照</button>
      <select id="pick_corner" style="margin-left:auto">
        <option value="">点击画面不改角点</option>
        <option value="BL">点击微调 BL</option>
        <option value="BR">点击微调 BR</option>
        <option value="TR">点击微调 TR</option>
        <option value="TL">点击微调 TL</option>
      </select>
    </div>
    <div class="canvas-wrap">
      <canvas id="cv" width="1280" height="720"></canvas>
    </div>
    <div class="hint" id="img_hint">提示：预检或真机运行结束后会自动刷新「识别预览」叠加图。</div>
    <div id="kf_wrap" style="margin-top:10px;display:none">
      <div style="font-size:13px;font-weight:600;color:var(--accent);margin-bottom:6px">📸 关键节点抓拍（抓取点 / 投放点）</div>
      <div id="kf_grid" style="display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:8px"></div>
    </div>
  </div>
</div>

<script>
let state = { pad_px:{}, arm_cm:{}, img_size:[1280,720], has_raw:false, has_preview:false };
let viewMode = 'preview';
let rawImg = new Image();
let prevImg = new Image();
let wasRunning = false;

function renderButtons() {
  const order = ['BL','BR','TR','TL'];
  let nextK = order.find(k => !state.arm_cm[k]) || '';
  for (const k of order) {
    const btn = document.getElementById('btn_' + k);
    const lbl = document.getElementById('lbl_' + k);
    const pt = state.arm_cm[k];
    btn.classList.toggle('recorded', !!pt);
    btn.classList.toggle('next', k === nextK);
    lbl.textContent = pt ? `(${pt[0].toFixed(2)}, ${pt[1].toFixed(2)}, z=${pt[2].toFixed(2)})` : '未记录';
  }
}

function drawCanvas() {
  const cv = document.getElementById('cv');
  const ctx = cv.getContext('2d');
  const img = (viewMode === 'preview' && state.has_preview) ? prevImg : rawImg;
  if (!img.complete || img.naturalWidth === 0) {
    ctx.fillStyle = '#0a121b'; ctx.fillRect(0,0,cv.width,cv.height);
    ctx.fillStyle = '#64748b'; ctx.font = '24px sans-serif';
    ctx.fillText('点击「📷 刷新拍照」或「🔍 预检 (Dry-Run)」获取实时画面', 40, 80);
    return;
  }
  cv.width = img.naturalWidth;
  cv.height = img.naturalHeight;
  ctx.drawImage(img, 0, 0);
  if (viewMode === 'raw' && state.pad_px) {
    const colors = { BL:'#ef4444', BR:'#f59e0b', TR:'#22c55e', TL:'#38bdf8' };
    const order = ['BL','BR','TR','TL'];
    const pts = order.map(k => state.pad_px[k]).filter(Boolean);
    if (pts.length === 4) {
      ctx.strokeStyle = '#facc15'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
      for (let i=1;i<4;i++) ctx.lineTo(pts[i][0], pts[i][1]);
      ctx.closePath(); ctx.stroke();
    }
    for (const k of order) {
      const p = state.pad_px[k];
      if (!p) continue;
      ctx.fillStyle = colors[k];
      ctx.beginPath(); ctx.arc(p[0], p[1], 8, 0, Math.PI*2); ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
      ctx.fillStyle = '#fff'; ctx.font = 'bold 18px sans-serif';
      ctx.fillText(`${k} (${Math.round(p[0])},${Math.round(p[1])})`, p[0]+10, p[1]-8);
    }
  }
}

function setView(m) {
  viewMode = m;
  document.getElementById('tab_raw').className = m==='raw' ? 'active' : 'secondary';
  document.getElementById('tab_preview').className = m==='preview' ? 'active' : 'secondary';
  drawCanvas();
}

function reloadImages() {
  const ts = Date.now();
  if (state.has_raw) { rawImg.onload = drawCanvas; rawImg.src = '/api/image?kind=raw&t=' + ts; }
  if (state.has_preview) { prevImg.onload = drawCanvas; prevImg.src = '/api/image?kind=preview&t=' + ts; }
}

async function fetchState() {
  const r = await fetch('/api/state');
  state = await r.json();
  document.getElementById('cam_ip').value = state.cam_ip || '10.87.245.196';
  document.getElementById('cam_ori').value = String(state.cam_orientation ?? 180);
  if (state.work_area_cm) document.getElementById('work_area').value = state.work_area_cm.join(',');
  renderButtons();
  if (!state.has_preview && state.has_raw) setView('raw');
  reloadImages();
}

async function pollRun() {
  try {
    const r = await fetch('/api/run_status');
    const d = await r.json();
    const badge = document.getElementById('run_badge');
    const box = document.getElementById('logbox');
    const busy = !!d.running;
    for (const id of ['btn_dry','btn_run','btn_home','btn_rest']) {
      document.getElementById(id).disabled = busy;
    }
    if (busy) {
      badge.textContent = '运行中: ' + d.kind;
      badge.className = 'badge run';
    } else if (d.returncode === 0) {
      badge.textContent = '完成 (OK)';
      badge.className = 'badge ok';
    } else if (d.returncode !== null) {
      badge.textContent = '退出码 ' + d.returncode;
      badge.className = 'badge err';
    } else {
      badge.textContent = '空闲';
      badge.className = 'badge';
    }
    if (d.log && box.textContent !== d.log) {
      const atBottom = (box.scrollHeight - box.scrollTop - box.clientHeight) < 40;
      box.textContent = d.log;
      if (atBottom) box.scrollTop = box.scrollHeight;
    }
    if (wasRunning && !busy) {
      state.has_raw = d.has_raw;
      state.has_preview = d.has_preview;
      if (d.has_preview) setView('preview');
      reloadImages();
      loadKeyframes();
    }
    wasRunning = busy;
  } catch (e) {}
}

async function loadKeyframes() {
  try {
    const r = await fetch('/api/keyframes');
    const d = await r.json();
    const wrap = document.getElementById('kf_wrap');
    const grid = document.getElementById('kf_grid');
    if (!d.files || d.files.length === 0) { wrap.style.display = 'none'; return; }
    wrap.style.display = 'block';
    const ts = Date.now();
    grid.innerHTML = d.files.map(fn =>
      `<div style="background:#080e16;border:1px solid var(--border);border-radius:8px;overflow:hidden">
         <img src="/api/keyframe_img?name=${encodeURIComponent(fn)}&t=${ts}" style="width:100%;display:block">
         <div style="padding:4px 6px;font-size:11px;color:var(--muted)">${fn}</div>
       </div>`
    ).join('');
  } catch (e) {}
}

async function startCycle(dryRun) {
  const wa = document.getElementById('work_area').value.split(',').map(Number);
  const r = await fetch('/api/run_cycle', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({
      dry_run: dryRun,
      reuse_img: document.getElementById('reuse_img').checked,
      safe_rest_on_exit: document.getElementById('safe_rest_exit').checked,
      cam_ip: document.getElementById('cam_ip').value.trim(),
      cam_orientation: Number(document.getElementById('cam_ori').value),
      work_area_cm: wa,
      speed: Number(document.getElementById('speed').value),
      grasp_z: Number(document.getElementById('grasp_z').value),
      lift_z: Number(document.getElementById('lift_z').value),
      grip_margin: Number(document.getElementById('grip_margin').value),
      offset_xy: document.getElementById('offset_xy').value.trim(),
      snap_keyframes: document.getElementById('snap_keyframes').checked,
    })
  });
  const d = await r.json();
  if (!r.ok) alert(d.error || '启动失败');
  pollRun();
}

async function doHome() {
  const r = await fetch('/api/home', { method:'POST' });
  const d = await r.json();
  if (!r.ok) alert(d.error || '复位失败');
  pollRun();
}

async function doSafeRest() {
  const r = await fetch('/api/safe_rest', { method:'POST' });
  const d = await r.json();
  if (!r.ok) alert(d.error || 'safe_rest 失败');
  pollRun();
}

async function doStop() {
  await fetch('/api/stop', { method:'POST' });
  pollRun();
}

async function doSnap() {
  const box = document.getElementById('logbox');
  box.textContent = '正在通过松果 CAM 拍照并识别黑垫四角...';
  try {
    const r = await fetch('/api/snap', {
      method:'POST', headers:{'Content-Type':'application/json'},
      body: JSON.stringify({
        cam_ip: document.getElementById('cam_ip').value.trim(),
        cam_orientation: Number(document.getElementById('cam_ori').value),
      })
    });
    const d = await r.json();
    if (!r.ok) throw new Error(d.error || '拍照失败');
    state.pad_px = d.pad_px; state.has_raw = true;
    setView('raw'); reloadImages();
    box.textContent = '拍照成功！可点击「🔍 预检 (Dry-Run)」或直接启动真机。';
  } catch (e) { box.textContent = '拍照失败: ' + e.message; }
}

async function recordCorner(corner) {
  const btn = document.getElementById('btn_' + corner);
  btn.disabled = true;
  try {
    const r = await fetch('/api/record', {
      method:'POST', headers:{'Content-Type':'application/json'},
      body: JSON.stringify({ corner })
    });
    const d = await r.json();
    if (!r.ok) throw new Error(d.error || '读取失败');
    state.arm_cm[corner] = d.tip_cm;
    renderButtons();
  } catch (e) { alert(`记录 ${corner} 失败: ` + e.message); }
  finally { btn.disabled = false; }
}

async function doClear() {
  await fetch('/api/clear', { method:'POST' });
  state.arm_cm = {};
  renderButtons();
}

async function doSave() {
  const wa = document.getElementById('work_area').value.split(',').map(Number);
  const r = await fetch('/api/save', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({ work_area_cm: wa, cam_orientation: Number(document.getElementById('cam_ori').value) })
  });
  const d = await r.json();
  if (!r.ok) { alert(d.error || '保存失败'); return; }
  state.has_preview = true;
  reloadImages(); setView('preview');
  document.getElementById('logbox').textContent = `标定已保存 (${d.mode}) -> ${d.saved}\n识别到 ${d.parts_count} 个工件, ${d.boxes_count} 个盒子`;
}

document.getElementById('cv').addEventListener('click', async (ev) => {
  const corner = document.getElementById('pick_corner').value;
  if (!corner || viewMode !== 'raw') return;
  const cv = ev.target;
  const rect = cv.getBoundingClientRect();
  const u = (ev.clientX - rect.left) * (cv.width / rect.width);
  const v = (ev.clientY - rect.top) * (cv.height / rect.height);
  const r = await fetch('/api/set_px', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({ corner, px: [Math.round(u*10)/10, Math.round(v*10)/10] })
  });
  const d = await r.json();
  if (r.ok) { state.pad_px = d.pad_px; drawCanvas(); }
});

fetchState();
loadKeyframes();
setInterval(pollRun, 800);
</script>
</body>
</html>
"""


def make_handler(out_path: str):
    class Handler(BaseHTTPRequestHandler):
        def _send_json(self, obj: dict[str, Any], code: int = 200) -> None:
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict[str, Any]:
            n = int(self.headers.get("Content-Length", "0"))
            if n <= 0:
                return {}
            return json.loads(self.rfile.read(n).decode("utf-8"))

        def log_message(self, fmt: str, *args: Any) -> None:
            pass

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/api/state":
                self._send_json(STATE)
            elif parsed.path == "/api/run_status":
                with RUN_LOCK:
                    self._send_json(
                        {
                            "running": RUN_STATE["running"],
                            "kind": RUN_STATE["kind"],
                            "returncode": RUN_STATE["returncode"],
                            "log": RUN_STATE["log"],
                            "has_raw": STATE["has_raw"],
                            "has_preview": STATE["has_preview"],
                        }
                    )
            elif parsed.path == "/api/keyframes":
                files = sorted(f for f in os.listdir(KEYFRAMES_DIR) if f.endswith(".jpg")) if os.path.isdir(KEYFRAMES_DIR) else []
                self._send_json({"files": files})
            elif parsed.path == "/api/keyframe_img":
                qs = parse_qs(parsed.query)
                name = os.path.basename(qs.get("name", [""])[0])
                path = os.path.join(KEYFRAMES_DIR, name)
                if not name.endswith(".jpg") or not os.path.exists(path):
                    self.send_error(404)
                    return
                data = Path(path).read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif parsed.path == "/api/image":
                qs = parse_qs(parsed.query)
                kind = qs.get("kind", ["raw"])[0]
                path = PREVIEW_IMG if kind == "preview" else RAW_IMG
                if not os.path.exists(path):
                    self.send_error(404)
                    return
                data = Path(path).read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            try:
                if parsed.path == "/api/snap":
                    data = self._read_json()
                    res = _snap_and_detect(
                        str(data.get("cam_ip", STATE["cam_ip"])),
                        int(data.get("cam_orientation", STATE["cam_orientation"])),
                    )
                    self._send_json(res)
                elif parsed.path == "/api/record":
                    data = self._read_json()
                    corner = str(data.get("corner", "")).upper()
                    if corner not in CORNER_ORDER:
                        raise ValueError(f"Invalid corner: {corner}")
                    res = _read_arm_tip_subprocess()
                    STATE["arm_cm"][corner] = res["tip_cm"]
                    self._send_json({"corner": corner, "tip_cm": res["tip_cm"], "q": res["q"]})
                elif parsed.path == "/api/set_px":
                    data = self._read_json()
                    corner = str(data.get("corner", "")).upper()
                    px = data.get("px")
                    if corner not in CORNER_ORDER or not isinstance(px, list) or len(px) != 2:
                        raise ValueError("Invalid corner or px")
                    STATE["pad_px"][corner] = [float(px[0]), float(px[1])]
                    self._send_json({"pad_px": STATE["pad_px"]})
                elif parsed.path == "/api/clear":
                    STATE["arm_cm"] = {}
                    self._send_json({"ok": True})
                elif parsed.path == "/api/run_cycle":
                    data = self._read_json()
                    _launch_cycle(out_path, data)
                    self._send_json({"ok": True})
                elif parsed.path == "/api/home":
                    _launch_home()
                    self._send_json({"ok": True})
                elif parsed.path == "/api/safe_rest":
                    _launch_safe_rest()
                    self._send_json({"ok": True})
                elif parsed.path == "/api/stop":
                    with RUN_LOCK:
                        proc = RUN_STATE.get("proc")
                    if proc is not None and proc.poll() is None:
                        proc.send_signal(signal.SIGINT)
                        _append_log("\n[STOP] 已发送 SIGINT 紧急停止（机械臂将保持当前姿态，不跌落）\n")
                    self._send_json({"ok": True})
                elif parsed.path == "/api/save":
                    data = self._read_json()
                    wa = [float(v) for v in data.get("work_area_cm", STATE["work_area_cm"])]
                    ori = int(data.get("cam_orientation", STATE["cam_orientation"]))
                    res = _compute_and_save(out_path, wa, ori)
                    self._send_json(res)
                else:
                    self.send_error(404)
            except Exception as e:
                self._send_json({"error": str(e)}, code=400)

    return Handler


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="PrintDock live control console & calibration web UI.")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--out", default=DEFAULT_CALIB_PATH)
    ap.add_argument("--cam-ip", default="10.87.245.196")
    args = ap.parse_args(argv)
    STATE["cam_ip"] = args.cam_ip

    srv = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(args.out))
    print(f"PrintDock Console listening on http://localhost:{args.port} (calib={args.out})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
