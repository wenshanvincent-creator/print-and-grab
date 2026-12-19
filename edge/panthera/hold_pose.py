"""Lock joints 1-6 where they are right now (the gripper J7 is left alone, so a gripped
camera stays gripped). Sends hold commands then exits; with motor_timeout_ms 0 the motors keep
holding until power-off or another program commands them.

    .venv/bin/python -u edge/panthera/hold_pose.py [--save NAME]   # also stores the pose in poses.json
"""
import json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_common import HERE, TMAX, open_robot

IDS = [1, 2, 3, 4, 5, 6]
r, ms = open_robot(IDS)
q = {i: float(ms[i].get_current_motor_state().position) for i in IDS}
for _ in range(10):
    for i in IDS:
        ms[i].pos_vel_MAXtqe(q[i], 0.3, TMAX[i])
    r.motor_send_cmd()
    time.sleep(0.02)
time.sleep(0.3)
for _ in range(3):
    r.send_get_motor_state_cmd(); time.sleep(0.03)
print("HOLDING:")
for i in IDS:
    s = ms[i].get_current_motor_state()
    print(f"  J{i} target {q[i]:+.4f}  now {s.position:+.4f}  mode {s.mode}  tq {s.torque:+.2f}  fault {s.fault}", flush=True)
if "--save" in sys.argv:
    name = sys.argv[sys.argv.index("--save") + 1]
    p = os.path.join(HERE, "poses.json")
    d = json.load(open(p)) if os.path.exists(p) else {}
    d[name] = {str(i): round(q[i], 4) for i in IDS}
    json.dump(d, open(p, "w"), indent=2, ensure_ascii=False)
    print(f"saved pose '{name}' to poses.json")
os._exit(0)
