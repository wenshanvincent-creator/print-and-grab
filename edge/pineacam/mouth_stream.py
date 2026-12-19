"""Runs ON the PineaCAM (MaixCAM2): face detect + 478-point face landmarks on device,
sends mouth position / openness to the Mac over UDP, draws it on the camera screen.

    python3 mouth_stream.py <mac_ip> [port=9998]

UDP JSON per frame:
  {"t": ms, "fps": f, "w": W, "h": H,
   "face": null | {"box": [x,y,w,h], "mouth": [x,y], "open": r, "width": px}}
`mouth` is the inner-lip centre in image pixels; `open` = inner-lip gap / mouth width
(about 0.0 closed, >0.3 wide open). Only the largest face is reported.
"""
import json
import math
import socket
import sys

from maix import app, camera, display, image, nn, time

MAC_IP = sys.argv[1]
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 9998

UP_LIP, LOW_LIP, CORNER_L, CORNER_R = 13, 14, 61, 291  # MediaPipe face-mesh indices

detector = nn.YOLO11(model="/root/models/yolo11s_face.mud", dual_buff=False)
marks = nn.FaceLandmarks(model="/root/models/face_landmarks.mud")
cam = camera.Camera(detector.input_width(), detector.input_height(), detector.input_format())
disp = display.Display()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

last = time.ticks_ms()
fps = 0.0
while not app.need_exit():
    img = cam.read()
    face = None
    objs = detector.detect(img, conf_th=0.5, iou_th=0.45, sort=1)
    if objs:
        o = max(objs, key=lambda b: b.w * b.h)
        std = marks.crop_image(img, o.x, o.y, o.w, o.h, o.points)
        res = marks.detect(std, 0.5, True, False) if std else None
        if res and res.valid:
            p = res.points  # flat [x0, y0, x1, y1, ...] in image coords (abs=True)
            pt = lambda i: (p[2 * i], p[2 * i + 1])
            up, lo, cl, cr = pt(UP_LIP), pt(LOW_LIP), pt(CORNER_L), pt(CORNER_R)
            mw = max(math.dist(cl, cr), 1.0)
            mx, my = (up[0] + lo[0]) / 2, (up[1] + lo[1]) / 2
            face = {"box": [o.x, o.y, o.w, o.h], "mouth": [round(mx, 1), round(my, 1)],
                    "open": round(math.dist(up, lo) / mw, 3), "width": round(mw, 1)}
            img.draw_rect(o.x, o.y, o.w, o.h, image.COLOR_GREEN, 2)
            img.draw_circle(int(mx), int(my), 6, image.COLOR_RED if face["open"] > 0.25 else image.COLOR_WHITE, -1)
    now = time.ticks_ms()
    fps = 0.9 * fps + 0.1 * (1000.0 / max(now - last, 1))
    last = now
    try:
        sock.sendto(json.dumps({"t": now, "fps": round(fps, 1), "w": img.width(), "h": img.height(), "face": face}).encode(),
                    (MAC_IP, PORT))
    except OSError:
        pass
    cx, cy = img.width() // 2, img.height() // 2
    img.draw_cross(cx, cy, image.COLOR_YELLOW, 12, 2)  # aim point (image centre)
    img.draw_string(4, 4, f"{fps:.0f} fps  open={face['open'] if face else '-'}", image.COLOR_WHITE, scale=1.5)
    disp.show(img)
