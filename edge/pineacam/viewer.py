"""Live viewer for the PineaCAM, served from the Mac.

    python3 viewer.py [--cam 10.30.246.56] [--port 8767]      then open http://localhost:8767

The camera runs snap_stream.py (latest JPEG on :8080). This server proxies those frames to the
browser, can start/stop the camera stream over SSH (cam_ctl.sh), and runs table_vision.py on the
current frame on demand ("识别零件") to show the pad, parts and box overlay.
Needs only the Python stdlib; detection uses the venv python passed with --vision-python.
"""
import argparse, json, os, subprocess, sys, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--cam", default="10.30.246.196")
ap.add_argument("--port", type=int, default=8767)
ap.add_argument("--vision-python", default=sys.executable)
ap.add_argument("--work", default="/tmp/cam_viewer")
a = ap.parse_args()
os.makedirs(a.work, exist_ok=True)

state = {"cam": a.cam, "frame": None, "t": 0.0, "err": "", "n": 0, "fps": 0.0, "busy": ""}
lock = threading.Lock()


def mac_ip():
    try:
        return subprocess.run(["ipconfig", "getifaddr", "en0"], capture_output=True, text=True, timeout=3).stdout.strip()
    except Exception:
        return ""


def poller():
    """Keep the newest frame in memory; one fetch loop no matter how many browser tabs are open."""
    times = []
    while True:
        try:
            with urllib.request.urlopen(f"http://{state['cam']}:8080/snap.jpg", timeout=3) as r:
                data = r.read()
            with lock:
                if data != state["frame"]:
                    state["frame"], state["t"] = data, time.time(); state["n"] += 1
                    times.append(state["t"]); times[:] = times[-10:]
                    state["fps"] = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0
                state["err"] = ""
            time.sleep(0.1)
        except Exception as e:
            with lock:
                state["err"] = type(e).__name__ + ": " + str(e)[:120]
            time.sleep(1.5)


def run_bg(name, cmd):
    def job():
        with lock:
            state["busy"] = name
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
            msg = (r.stdout + r.stderr).strip().splitlines()[-1:] or ["ok"]
        except Exception as e:
            msg = [str(e)]
        with lock:
            state["busy"] = ""; state["last_action"] = f"{name}: {msg[0][:160]}"
    threading.Thread(target=job, daemon=True).start()


def detect():
    with lock:
        frame = state["frame"]
    if not frame:
        return {"error": "还没有画面"}
    img, js, out = (os.path.join(a.work, n) for n in ("det.jpg", "det.json", "det_vis.jpg"))
    open(img, "wb").write(frame)
    r = subprocess.run([a.vision_python, "-I", os.path.join(HERE, "table_vision.py"), "--img", img, "--json", js, "--out", out],
                       capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        return {"error": (r.stderr.strip().splitlines() or ["vision failed"])[-1]}
    d = json.load(open(js)); d["t"] = time.time()
    return d


def PAGE():
    with open(os.path.join(HERE, "viewer.html"), encoding="utf-8") as f:  # re-read each time: edits show on reload
        return f.read()


class H(BaseHTTPRequestHandler):
    def log_message(self, *x):
        pass

    def send(self, code, body, ctype):
        self.send_response(code); self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(body)))
        self.end_headers(); self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            return self.send(200, PAGE().encode(), "text/html; charset=utf-8")
        if u.path == "/frame.jpg":
            with lock:
                f = state["frame"]
            return self.send(200, f, "image/jpeg") if f else self.send(503, b"no frame", "text/plain")
        if u.path == "/crop.json":
            p = os.path.join(HERE, "crop.json")
            return self.send(200, open(p, "rb").read(), "application/json") if os.path.exists(p) else self.send(404, b"", "text/plain")
        if u.path == "/det.jpg":
            p = os.path.join(a.work, "det_vis.jpg")
            return self.send(200, open(p, "rb").read(), "image/jpeg") if os.path.exists(p) else self.send(404, b"", "text/plain")
        if u.path == "/status":
            with lock:
                s = {k: state.get(k) for k in ("cam", "t", "err", "n", "fps", "busy", "last_action")}
            s["age"] = time.time() - s["t"] if s["t"] else None
            return self.send(200, json.dumps(s).encode(), "application/json")
        self.send(404, b"", "text/plain")

    def do_POST(self):
        u = urlparse(self.path); q = parse_qs(u.query)
        if u.path == "/cam":
            ip = q.get("ip", [""])[0].strip()
            if ip and all(c.isdigit() or c == "." for c in ip):
                with lock:
                    state["cam"], state["frame"], state["t"], state["n"] = ip, None, 0.0, 0
            return self.send(200, b"{}", "application/json")
        if u.path == "/stream/start":
            run_bg("启动出图", [os.path.join(HERE, "cam_ctl.sh"), "start", state["cam"], mac_ip(), "snap_stream.py", "8080"])
            return self.send(200, b"{}", "application/json")
        if u.path == "/stream/stop":
            run_bg("停止出图", [os.path.join(HERE, "cam_ctl.sh"), "stop", state["cam"]])
            return self.send(200, b"{}", "application/json")
        if u.path == "/detect":
            return self.send(200, json.dumps(detect()).encode(), "application/json")
        if u.path == "/padcal":
            n = int(self.headers.get("Content-Length", 0))
            c = json.loads(self.rfile.read(n) or b"{}")
            try:
                corners = {k: [float(c["corners"][k][0]), float(c["corners"][k][1])] for k in ("TL", "TR", "BL", "BR")}
                size = [int(c["size"][0]), int(c["size"][1])]
            except Exception:
                return self.send(400, b'{"error":"bad corners"}', "application/json")
            json.dump({"size": size, "corners": corners, "manual": True, "t": time.time()},
                      open(os.path.join(HERE, "pad_cache.json"), "w"), indent=1)
            return self.send(200, b'{"ok":true}', "application/json")
        if u.path == "/save":
            with lock:
                f = state["frame"]
            if not f:
                return self.send(503, b'{"error":"no frame"}', "application/json")
            p = os.path.join(a.work, time.strftime("snap_%H%M%S.jpg")); open(p, "wb").write(f)
            return self.send(200, json.dumps({"path": p}).encode(), "application/json")
        self.send(404, b"", "text/plain")


threading.Thread(target=poller, daemon=True).start()
print(f"viewer on http://localhost:{a.port}  (camera {a.cam})", flush=True)
ThreadingHTTPServer(("127.0.0.1", a.port), H).serve_forever()
