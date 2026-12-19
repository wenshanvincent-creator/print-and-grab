"""Runs ON the PineaCAM (MaixCAM2): on-device YOLO11 pose -> UDP JSON to the Mac,
and draws the skeleton on the camera's own screen.

    python3 pose_stream.py <mac_ip> [port=9999] [model=yolo11s_pose]

Each UDP packet (one per frame) is JSON:
  {"t": ms, "fps": f, "w": 640, "h": 480,
   "people": [{"score": s, "box": [x,y,w,h], "kp": [[x,y,conf] x17]}]}
Keypoints follow COCO order: 0 nose, 1/2 eyes, 3/4 ears, 5/6 shoulders, 7/8 elbows,
9/10 wrists, 11/12 hips, 13/14 knees, 15/16 ankles (left/right). Missing = [-1,-1,0].
"""
import json
import socket
import sys

from maix import app, camera, display, image, nn, time

MAC_IP = sys.argv[1]
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 9999
MODEL = sys.argv[3] if len(sys.argv) > 3 else "yolo11s_pose"

detector = nn.YOLO11(model=f"/root/models/{MODEL}.mud")
cam = camera.Camera(detector.input_width(), detector.input_height(), detector.input_format())
disp = display.Display()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

last = time.ticks_ms()
fps = 0.0
while not app.need_exit():
    img = cam.read()
    objs = detector.detect(img, conf_th=0.5, iou_th=0.45, keypoint_th=0.3)
    people = []
    for o in objs:
        pts = list(o.points)  # flat [x0, y0, x1, y1, ...], -1 when missing
        kp = []
        for i in range(17):
            x, y = pts[2 * i], pts[2 * i + 1]
            kp.append([x, y, 1.0 if x >= 0 and y >= 0 else 0.0])
        people.append({"score": round(o.score, 3), "box": [o.x, o.y, o.w, o.h], "kp": kp})
        detector.draw_pose(img, o.points, 6, image.COLOR_GREEN)
    now = time.ticks_ms()
    dt = max(now - last, 1)
    last = now
    fps = 0.9 * fps + 0.1 * (1000.0 / dt)
    msg = {"t": now, "fps": round(fps, 1), "w": img.width(), "h": img.height(), "people": people}
    try:
        sock.sendto(json.dumps(msg).encode(), (MAC_IP, PORT))
    except OSError:
        pass
    img.draw_string(4, 4, f"{fps:.1f} fps  {len(people)} person", image.COLOR_WHITE, scale=1.5)
    disp.show(img)
