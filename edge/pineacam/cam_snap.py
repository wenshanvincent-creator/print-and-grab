"""Runs ON the PineaCAM (MaixCAM2). Captures one still and saves it as JPEG.

    python3 cam_snap.py [width height] [out.jpg]
Max resolution that works: 2560x1440 (YVU420SP -> JPEG). 3840x2160 hangs.
RGB888 is limited to < 1920x1080. Needs the launcher UI stopped (see grab.sh).
"""
import sys
from maix import camera, image

w, h = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (2560, 1440)
out = sys.argv[3] if len(sys.argv) > 3 else "/root/snap.jpg"
cam = camera.Camera(w, h, image.Format.FMT_YVU420SP)
SETTLE = int(sys.argv[4]) if len(sys.argv) > 4 else 25
for _ in range(SETTLE):  # let auto-exposure / white balance settle
    img = cam.read()
img.to_format(image.Format.FMT_JPEG).save(out)
print("OK", w, h, out, flush=True)
