"""Runs ON the PineaCAM. Keeps the camera open and serves the latest frame over HTTP,
so the Mac can grab stills in < 1 s without stopping/starting the camera each time
(doing that repeatedly made the camera reboot).

    started by:  edge/pineacam/cam_ctl.sh start <cam_ip> <mac_ip> snap_stream.py 8080
    fetch:       curl -s http://<cam_ip>:8080/snap.jpg -o snap.jpg
"""
import os, sys, threading, time
from http.server import BaseHTTPRequestHandler, HTTPServer
from maix import camera, image

PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8080
W, H = int(os.environ.get("SNAP_W", 1280)), int(os.environ.get("SNAP_H", 720))  # 1080p encoding seemed to brown out the battery
TMP, OUT = "/dev/shm/snap_tmp.jpg", "/dev/shm/snap.jpg"


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if not self.path.startswith("/snap.jpg") or not os.path.exists(OUT):
            self.send_error(404); return
        data = open(OUT, "rb").read()
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


threading.Thread(target=HTTPServer(("0.0.0.0", PORT), Handler).serve_forever, daemon=True).start()
cam = camera.Camera(W, H, image.Format.FMT_YVU420SP)
print("snap_stream on port", PORT, flush=True)
last = 0
while True:
    img = cam.read()  # keep reading so exposure stays settled
    if time.time() - last > 0.5:
        img.to_format(image.Format.FMT_JPEG).save(TMP)
        os.replace(TMP, OUT)
        last = time.time()
