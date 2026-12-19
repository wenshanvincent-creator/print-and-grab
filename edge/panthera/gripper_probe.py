"""Find the gripper's travel: drive J7 slowly each way with a low torque cap until it stalls.

    python gripper_probe.py          # jaws must be empty, hands clear
Writes gripper.json: {"stall_minus": rad, "stall_plus": rad}. Leaves J7 holding at the
middle of the travel.
"""
import json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_common import open_robot

CAP, SPEED, MAXTRAVEL = 0.4, 0.4, 5.0
robot, m = open_robot([7]); g = m[7]


def read():
    robot.send_get_motor_state_cmd(); robot.motor_send_cmd(); time.sleep(0.02)
    s = g.get_current_motor_state()
    p = float(s.position)
    if abs(p) > 50:
        print("ERR not responding"); os._exit(5)
    return p, float(s.torque)


def sweep(direction):
    p0, _ = read(); cmd = p0; hist = []
    while abs(cmd - p0) < MAXTRAVEL:
        cmd += direction * SPEED * 0.02
        g.pos_vel_MAXtqe(cmd, SPEED, CAP); robot.motor_send_cmd()
        p, tq = read(); hist.append(p); hist = hist[-25:]
        if len(hist) == 25 and abs(hist[-1] - hist[0]) < 0.01 and abs(cmd - p) > 0.08:
            g.pos_vel_MAXtqe(p, SPEED, CAP); robot.motor_send_cmd()
            return p, tq
        time.sleep(0.01)
    return read()


start, _ = read()
print(f"J7 start {start:+.3f}", flush=True)
lo, tlo = sweep(-1); print(f"stall going minus at {lo:+.3f} (torque {tlo:+.2f})", flush=True)
hi, thi = sweep(+1); print(f"stall going plus  at {hi:+.3f} (torque {thi:+.2f})", flush=True)
mid = (lo + hi) / 2
t_end = time.time() + 3
while time.time() < t_end:
    g.pos_vel_MAXtqe(mid, SPEED, CAP); robot.motor_send_cmd(); time.sleep(0.05)
p, _ = read()
json.dump({"stall_minus": round(lo, 4), "stall_plus": round(hi, 4), "travel": round(hi - lo, 4)},
          open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gripper.json"), "w"), indent=1)
print(f"travel {hi - lo:.3f} rad; holding at middle {p:+.3f}", flush=True)
os._exit(0)
