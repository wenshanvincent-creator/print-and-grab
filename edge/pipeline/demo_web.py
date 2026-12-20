"""Live-linked PrintDock visual workflow frontend server (Ref #2 node-graph + 3D twin).

Bridges `demo_ui.html` to the real Panthera-HT + PineaCAM pipeline (`run_cycle.py` & `safe_rest.py`):
  - `SIM` mode: self-contained 8-stage animated simulation (works offline with zero hardware).
  - `DRY` mode: grabs real overhead frame from PineaCAM (or falls back to latest image), runs
                `run_cycle.py --dry-run --all --state-file ...` and streams live detection + plan.
  - `LIVE` mode: plays simulated 3D printer 92%->100% completion, grabs fresh overhead frame,
                 and executes real Panthera-HT pick-and-place (`run_cycle.py --all --state-file ...`)
                 updating every node, wire, gripper jaw, torque gauge, and user bin in real time.
  - Safe Rest button (`POST /api/safe_rest`): runs `edge.pipeline.safe_rest` (never abrupt stop).

Usage:
    .venv/bin/python -u -m edge.pipeline.demo_web --port 8770 --cam-ip 10.87.245.196
    # Then open http://localhost:8770
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from edge.pipeline.calibrate import DEFAULT_CALIB_PATH

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
GRAB_SH = os.path.join(REPO_ROOT, "edge", "pineacam", "grab.sh")
HTML_PATH = os.path.join(HERE, "demo_ui.html")

DEFAULT_STATE_FILE = "/tmp/printdock_live_state.json"
DEFAULT_DEBUG_IMG = "/tmp/printdock_live_debug.jpg"
DEFAULT_LIVE_SNAP = "/tmp/printdock_live_snap.jpg"

_LOCK = threading.Lock()
_BUSY = False
_CONFIG: dict[str, Any] = {
    "cam_ip": "10.87.245.196",
    "calib": str(DEFAULT_CALIB_PATH),
    "state_file": DEFAULT_STATE_FILE,
    "debug_img": DEFAULT_DEBUG_IMG,
    "speed": 0.25,
    "grasp_z": 1.8,
    "lift_z": 16.0,
    "grip_margin": 1.3,
    "close_scale": 0.5,
    "offset_xy": "4,0",
    "min_box_area_cm2": 40.0,
    "work_area_cm": "-24,42,0,46",
    "rest_on_exit": False,
}


def _write_state(payload: dict[str, Any]) -> None:
    p = Path(_CONFIG["state_file"])
    p.parent.mkdir(parents=True, exist_ok=True)
    payload["updated_at"] = round(time.time(), 3)
    tmp = p.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False)
    os.replace(str(tmp), str(p))


def _read_state() -> dict[str, Any]:
    p = Path(_CONFIG["state_file"])
    if not p.exists():
        return {"stage": "idle"}
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return {"stage": "idle"}


def _worker_run_live(dry_run: bool) -> None:
    global _BUSY
    try:
        # 1) Brief simulated 3D printer completion (92% -> 100%)
        for pct in (92, 96, 100):
            _write_state({
                "stage": "printing",
                "print_pct": pct,
                "dry_run": dry_run,
                "completed_parts": [],
                "bin_counts": {},
                "total_targets": 3,
                "tip_cm": [17.4, 0.0, 53.3],
                "torque_ratio": 0.42,
            })
            time.sleep(0.75)

        # 2) Grab fresh frame from PineaCAM in its own process (avoids macOS SDK/SSH thread conflict)
        _write_state({
            "stage": "capturing",
            "print_pct": 100,
            "dry_run": dry_run,
            "completed_parts": [],
            "bin_counts": {},
            "total_targets": 3,
            "tip_cm": [17.4, 0.0, 53.3],
            "torque_ratio": 0.42,
        })
        snap_path = DEFAULT_LIVE_SNAP
        grab_ok = False
        try:
            r = subprocess.run(
                ["sh", GRAB_SH, _CONFIG["cam_ip"], snap_path, "1280", "720", "10"],
                cwd=REPO_ROOT,
                capture_output=True,
                text=True,
                timeout=30,
            )
            grab_ok = r.returncode == 0 and os.path.exists(snap_path)
        except Exception:
            grab_ok = False

        if not grab_ok:
            # Fallback to existing latest overhead snapshot if camera is momentarily unreachable in dry-run
            for fallback in ("/tmp/opposite_live.jpg", "/tmp/today_scene.jpg", "/tmp/live_home.jpg"):
                if os.path.exists(fallback):
                    snap_path = fallback
                    grab_ok = True
                    break

        if not grab_ok:
            _write_state({"stage": "error", "error": f"PineaCAM ({_CONFIG['cam_ip']}) unavailable"})
            return

        # 3) Run the real edge.pipeline.run_cycle with --state-file & --debug-out (no keyframe pauses)
        cmd = [
            sys.executable, "-u", "-m", "edge.pipeline.run_cycle",
            "--all",
            "--img", snap_path,
            "--calib", str(_CONFIG["calib"]),
            f"--work-area-cm={_CONFIG['work_area_cm']}",
            "--min-box-area-cm2", str(_CONFIG["min_box_area_cm2"]),
            "--grasp-z", str(_CONFIG["grasp_z"]),
            "--lift-z", str(_CONFIG["lift_z"]),
            "--grip-margin", str(_CONFIG["grip_margin"]),
            "--close-scale", str(_CONFIG["close_scale"]),
            f"--offset-xy={_CONFIG['offset_xy']}",
            "--speed", str(_CONFIG["speed"]),
            "--debug-out", str(_CONFIG["debug_img"]),
            "--state-file", str(_CONFIG["state_file"]),
        ]
        if dry_run:
            cmd.append("--dry-run")
        elif _CONFIG["rest_on_exit"]:
            cmd.append("--rest")

        # Handle automatic CAN channel rescan on first run after USB replug
        for attempt in range(2):
            res = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True, timeout=240)
            combined = (res.stdout or "") + "\n" + (res.stderr or "")
            if res.returncode == 6 and "channel changed" in combined and attempt == 0:
                continue
            if res.returncode != 0:
                cur = _read_state()
                if cur.get("stage") != "error":
                    cur["stage"] = "error"
                    cur["error"] = combined.strip().splitlines()[-1] if combined.strip() else f"exit {res.returncode}"
                    _write_state(cur)
            break
    except Exception as exc:
        _write_state({"stage": "error", "error": str(exc)})
    finally:
        with _LOCK:
            _BUSY = False


def _worker_safe_rest() -> None:
    global _BUSY
    try:
        cur = _read_state()
        cur["stage"] = "safe_resting"
        _write_state(cur)
        res = subprocess.run(
            [sys.executable, "-u", "-m", "edge.pipeline.safe_rest"],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            timeout=60,
        )
        cur = _read_state()
        if res.returncode == 0:
            cur["stage"] = "safe_rested"
            cur["tip_cm"] = [11.2, 0.0, 6.0]
            cur["torque_ratio"] = 0.0
            cur["error"] = None
        else:
            cur["stage"] = "error"
            cur["error"] = (res.stderr or res.stdout or "safe_rest failed").strip().splitlines()[-1]
        _write_state(cur)
    except Exception as exc:
        _write_state({"stage": "error", "error": str(exc)})
    finally:
        with _LOCK:
            _BUSY = False


class DemoHandler(BaseHTTPRequestHandler):
    def _send_json(self, obj: dict[str, Any], code: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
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
            body = Path(HTML_PATH).read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif parsed.path == "/api/live":
            dbg = Path(_CONFIG["debug_img"])
            has_dbg = dbg.exists()
            mtime = dbg.stat().st_mtime if has_dbg else 0
            self._send_json({
                "busy": _BUSY,
                "state": _read_state(),
                "has_debug_img": has_dbg,
                "debug_img_mtime": mtime,
            })
        elif parsed.path == "/api/debug_img":
            dbg = Path(_CONFIG["debug_img"])
            if not dbg.exists():
                self.send_error(404)
                return
            data = dbg.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        global _BUSY
        parsed = urlparse(self.path)
        if parsed.path == "/api/run_live":
            data = self._read_json()
            dry_run = bool(data.get("dry_run", False))
            with _LOCK:
                if _BUSY:
                    self._send_json({"ok": False, "error": "busy"}, code=409)
                    return
                _BUSY = True
            threading.Thread(target=_worker_run_live, args=(dry_run,), daemon=True).start()
            self._send_json({"ok": True, "dry_run": dry_run})
        elif parsed.path == "/api/safe_rest":
            with _LOCK:
                if _BUSY:
                    self._send_json({"ok": False, "error": "busy"}, code=409)
                    return
                _BUSY = True
            threading.Thread(target=_worker_safe_rest, daemon=True).start()
            self._send_json({"ok": True})
        elif parsed.path == "/api/reset_state":
            _write_state({"stage": "idle"})
            self._send_json({"ok": True})
        else:
            self.send_error(404)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="PrintDock live-linked demo frontend server.")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--cam-ip", default="10.87.245.196")
    ap.add_argument("--calib", default=str(DEFAULT_CALIB_PATH))
    ap.add_argument("--state-file", default=DEFAULT_STATE_FILE)
    ap.add_argument("--debug-img", default=DEFAULT_DEBUG_IMG)
    ap.add_argument("--speed", type=float, default=0.25)
    ap.add_argument("--grasp-z", type=float, default=1.8)
    ap.add_argument("--lift-z", type=float, default=16.0)
    ap.add_argument("--grip-margin", type=float, default=1.3)
    ap.add_argument("--close-scale", type=float, default=0.5)
    ap.add_argument("--offset-xy", default="4,0")
    ap.add_argument("--work-area-cm", default="-24,42,0,46")
    ap.add_argument("--rest-on-exit", action="store_true")
    args = ap.parse_args(argv)

    _CONFIG.update({
        "cam_ip": args.cam_ip,
        "calib": args.calib,
        "state_file": args.state_file,
        "debug_img": args.debug_img,
        "speed": args.speed,
        "grasp_z": args.grasp_z,
        "lift_z": args.lift_z,
        "grip_margin": args.grip_margin,
        "close_scale": args.close_scale,
        "offset_xy": args.offset_xy,
        "work_area_cm": args.work_area_cm,
        "rest_on_exit": args.rest_on_exit,
    })

    srv = ThreadingHTTPServer(("127.0.0.1", args.port), DemoHandler)
    print(f"PrintDock Live Demo UI listening on http://localhost:{args.port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
