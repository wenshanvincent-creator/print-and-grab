"""Stream J1-J6 angles + URDF tip position to a file while a person hand-guides the arm.

    python touch_logger.py [--release] [--out FILE] [--seconds N]

--release : stop (limp) J1-J6 after a 3 s countdown. SUPPORT THE ARM FIRST, it falls under gravity.
Without --release it only reads (the joints keep whatever command they had).

FILE (default /tmp/panthera_touch.json) is rewritten 10x/s with the latest sample:
  {"t":..., "q":[6 rad], "tip":[x,y,z m], "still": bool}
Another process snapshots it when the operator says "point N reached".
"""
import argparse, json, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_common import open_robot
from kinematics import fk

ap = argparse.ArgumentParser()
ap.add_argument("--release", action="store_true")
ap.add_argument("--out", default="/tmp/panthera_touch.json")
ap.add_argument("--seconds", type=float, default=900)
a = ap.parse_args()

IDS = [1, 2, 3, 4, 5, 6]
robot, m = open_robot(IDS)


def read():
    robot.send_get_motor_state_cmd(); robot.motor_send_cmd(); time.sleep(0.02)
    q = [float(m[i].get_current_motor_state().position) for i in IDS]
    if any(abs(v) > 50 for v in q):
        print("ERR motor not responding", q, flush=True); os._exit(5)
    return q


print("start q", np.round(read(), 4).tolist(), flush=True)
if a.release:
    for k in (3, 2, 1):
        print(f"releasing J1-J6 in {k}...", flush=True); time.sleep(1)
    for i in IDS:
        m[i].stop()
    robot.motor_send_cmd()
    print("RELEASED", flush=True)

hist, t0 = [], time.time()
while time.time() - t0 < a.seconds:
    q = read()
    hist.append(q); hist = hist[-10:]
    still = len(hist) == 10 and float(np.ptp(np.array(hist), axis=0).max()) < 0.003
    p, _ = fk(q)
    tmp = a.out + ".tmp"
    json.dump({"t": time.time(), "q": q, "tip": p.tolist(), "still": still}, open(tmp, "w"))
    os.replace(tmp, a.out)
    time.sleep(0.08)
print("time up", flush=True)
os._exit(0)
