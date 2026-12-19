"""Runs on the Mac: receives pose JSON from pose_stream.py and prints rehab-relevant
signals once per second (fps, people, wrist heights, shoulder shrug, trunk tilt).

    python3 edge/pineacam/pose_recv.py [port=9999] [seconds=0 (forever)]
"""
import json
import math
import socket
import sys
import time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 9999
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 0

NOSE, LSH, RSH, LEL, REL, LWR, RWR, LHIP, RHIP = 0, 5, 6, 7, 8, 9, 10, 11, 12


def ok(p):
    return p[2] > 0


def signals(kp):
    """Image coords: y grows downward. Returns dict of simple posture signals."""
    out = {}
    ls, rs = kp[LSH], kp[RSH]
    if ok(ls) and ok(rs):
        sw = math.dist(ls[:2], rs[:2])  # shoulder width = scale reference
        out["shoulder_w"] = round(sw, 1)
        # Shoulder tilt: + means right shoulder higher (in image) than left.
        out["tilt_deg"] = round(math.degrees(math.atan2(ls[1] - rs[1], abs(rs[0] - ls[0]) + 1e-6)), 1)
        if ok(kp[NOSE]):
            # Neck length relative to shoulder width: drops when shoulders shrug up.
            mid_y = (ls[1] + rs[1]) / 2
            out["neck_ratio"] = round((mid_y - kp[NOSE][1]) / sw, 3)
        for name, wr, sh in (("L", LWR, LSH), ("R", RWR, RSH)):
            if ok(kp[wr]):
                # Wrist height above its shoulder, in shoulder widths (+ = above shoulder).
                out[f"{name}_wrist_up"] = round((kp[sh][1] - kp[wr][1]) / sw, 2)
                out[f"{name}_wrist_out"] = round((kp[wr][0] - kp[sh][0]) / sw, 2)
    return out


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
sock.settimeout(1.0)
print(f"listening on :{PORT}", flush=True)
t0 = time.time()
last_print = 0
n = 0
while not DUR or time.time() - t0 < DUR:
    try:
        data, addr = sock.recvfrom(65535)
    except socket.timeout:
        print("… no packets", flush=True)
        continue
    n += 1
    msg = json.loads(data)
    if time.time() - last_print >= 1.0:
        last_print = time.time()
        ppl = msg["people"]
        best = max(ppl, key=lambda p: p["box"][2] * p["box"][3]) if ppl else None
        sig = signals(best["kp"]) if best else {}
        print(f"fps={msg['fps']:5.1f} pkts/s={n:3d} people={len(ppl)} {sig}", flush=True)
        n = 0
