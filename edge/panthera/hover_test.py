"""Hover test (after R1): IK from table_frame.json, move the gripper centre to 3 cm above
each pad corner, pause, and measure where it actually is.

    python hover_test.py --dry-run     # print the plan + path clearance, no motion
    python hover_test.py               # run on the arm (support person ready)

Path: current -> 12 cm above corner -> 3 cm above corner (pause) -> 12 cm above -> next ...
Ends holding 12 cm above the last corner (motors stay in position mode).
After each move a closed-loop correction nudges the command until every joint is within
--settle-tol of the IK angles (friction/gravity leave 0.03-0.09 rad otherwise).
Safety: joint speed <= --speed rad/s, every segment checked for >= 1.5 cm clearance above the
pad in the URDF model, abort-and-hold if any joint lags its command by > 0.25 rad.
"""
import argparse, json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kinematics import fk, ik_position, CHAIN, _rot

ap = argparse.ArgumentParser()
ap.add_argument("--dry-run", action="store_true")
ap.add_argument("--speed", type=float, default=0.3)
ap.add_argument("--hover", type=float, default=3.0, help="cm above the pad")
ap.add_argument("--high", type=float, default=12.0, help="cm above the pad while travelling")
ap.add_argument("--pause", type=float, default=5.0)
ap.add_argument("--order", default="TL,TR,BR,BL")
ap.add_argument("--start", help="6 comma-separated joint angles (dry run without the arm)")
ap.add_argument("--keepout", action="append", default=[],
                help="no-go box in base frame cm: x0,x1,y0,y1,z1 (from the table up to z1); repeatable")
ap.add_argument("--parts", help="parts.json from edge/pineacam/table_vision.py: visit each part instead of --order")
ap.add_argument("--settle-tol", type=float, default=0.01, help="rad, closed-loop correction target")
a = ap.parse_args()

# position-mode torque caps (N*m). Gravity at these poses needs ~4 N*m on J2/J3 (URDF masses).
CAP = {1: 1.5, 2: 6.0, 3: 6.0, 4: 2.5, 5: 1.0, 6: 1.0}
LAG_ABORT = 0.25
IDS = [1, 2, 3, 4, 5, 6]

tf = json.load(open(os.path.join(HERE, "table_frame.json")))
R = np.array(tf["R_table_to_base"]); t = np.array(tf["t_table_to_base_cm"])
W, H = tf["table_size_cm"]; z0 = tf["table_z_cm"]
CORNERS = {"TL": (0, H), "TR": (W, H), "BL": (0, 0), "BR": (W, 0),
           "TM": (W / 2, H), "BM": (W / 2, 0), "C": (W / 2, H / 2)}  # M = edge middle, C = centre


def base_xyz(corner, dz_cm):
    xy = R @ np.array(CORNERS[corner], float) + t
    return np.r_[xy, z0 + dz_cm] / 100


def solve(target, seed=None):
    yaw = np.arctan2(target[1], target[0])
    seeds = ([seed] if seed is not None else []) + [[yaw, 1.2, 0.6, -0.4, 0, 0], [yaw, 0.6, 0.2, -0.5, 0, 0],
                                                    [yaw, 1.6, 0.9, -0.4, 0, 0]]
    sols = []
    for s in seeds:
        s = np.array(s, float); s[4:] = 0  # wrist yaw/roll straight
        q, e = ik_position(target, s, fix=(4, 5), iters=600, down=0.05)
        if e < 0.002:
            sols.append((-fk(q)[1][2, 0], np.abs(q - seeds[0]).sum(), q))  # most downward, then closest
    if not sols:
        sys.exit(f"IK failed for {np.round(target * 100, 1)} cm")
    sols.sort(key=lambda s: (round(s[0], 1), s[1]))
    return sols[0][2]


def points(q):
    p, Rm, i, out = np.zeros(3), np.eye(3), 0, []
    for c in CHAIN:
        p = p + Rm @ c["xyz"]; Rm = Rm @ c["R"]
        if c["type"] == "revolute":
            Rm = Rm @ _rot(c["axis"], q[i]); i += 1
        out.append(p.copy())
    return np.array(out)


BOXES = [[float(v) for v in b.split(",")] for b in a.keepout]


def clearance(qa, qb):
    """lowest point (cm above pad) of joints 2..tip along a joint-space straight line,
    or -1 if any sampled point (incl. link midpoints) enters a keep-out box"""
    low = 1e9
    for s in np.linspace(0, 1, 60):
        P = points(qa + (qb - qa) * s)[2:] * 100
        P = np.vstack([P, (P[1:] + P[:-1]) / 2])  # link midpoints too
        low = min(low, P[:, 2].min() - z0)
        for x0, x1, y0, y1, z1 in BOXES:
            if ((P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1) & (P[:, 2] < z1)).any():
                return -1.0
    return low


# ---------- plan ----------
if a.start:
    q_now = np.array([float(v) for v in a.start.split(",")])
    robot = None
else:
    from arm_common import open_robot
    robot, m = open_robot(IDS)

    def read():
        robot.send_get_motor_state_cmd(); robot.motor_send_cmd(); time.sleep(0.02)
        q = np.array([float(m[i].get_current_motor_state().position) for i in IDS])
        if np.abs(q).max() > 50:
            print("ERR motor not responding", q, flush=True); os._exit(5)
        return q
    q_now = read()

if a.parts:
    for p in json.load(open(a.parts))["parts"]:
        CORNERS[f"part{p['id']}"] = tuple(p["table_cm"])
    names = [f"part{p['id']}" for p in json.load(open(a.parts))["parts"]]
else:
    names = a.order.split(",")
plan, prev = [], q_now
for c in names:
    hi = solve(base_xyz(c, a.high), prev)
    lo = solve(base_xyz(c, a.hover), hi)
    plan += [(f"{c} high", hi, base_xyz(c, a.high), 0), (f"{c} hover", lo, base_xyz(c, a.hover), a.pause),
             (f"{c} high", hi, base_xyz(c, a.high), 0)]
    prev = hi

print("start q", np.round(q_now, 3).tolist(), flush=True)
prev, ok = q_now, True
for name, q, tgt, _ in plan:
    cl = clearance(prev, q)
    flag = "" if cl >= 1.5 else ("   <-- KEEP-OUT BOX" if cl == -1 else "   <-- TOO LOW")
    ok &= cl >= 1.5
    print(f"{name:9s} target cm {np.round(tgt * 100, 1).tolist()}  q {np.round(q, 3).tolist()}  "
          f"min clearance {cl:5.1f} cm{flag}", flush=True)
    prev = q
if not ok:
    print("ABORT: a segment passes too close to the pad", flush=True); os._exit(3)
if a.dry_run or robot is None:
    print("dry run, no motion", flush=True); os._exit(0)


# ---------- execute ----------
def command(q):
    for k, i in enumerate(IDS):
        m[i].pos_vel_MAXtqe(float(q[k]), 0.6, CAP[i])
    robot.motor_send_cmd()


def hold_here(msg):
    q = read(); command(q)
    print(f"{msg}: holding at {np.round(q, 3).tolist()}", flush=True)
    os._exit(4)


command(q_now); time.sleep(0.3)
results = []
carry = np.zeros(6); bias_next = np.zeros(6)
try:
    cur = q_now
    for name, q, tgt, pause in plan:
        dur = max(np.abs(q - cur).max() / a.speed, 0.5)
        n = int(dur * 50)
        for s in range(1, n + 1):
            cmd = cur + (q - cur) * (s / n) + carry * (1 - s / n) + bias_next * (s / n)
            command(cmd)
            meas = read()
            ref = cur + (q - cur) * (s / n)
            lag = np.abs(meas - ref).max()
            if lag > LAG_ABORT:
                hold_here(f"ABORT {name}: joint {int(np.argmax(np.abs(meas - ref))) + 1} lag {lag:.2f} rad")
            time.sleep(max(0, 0.02 - 0.02))
        # closed-loop correction: push the command by the remaining error until every joint is within tol
        bias = np.zeros(6); t_fix = time.time() + 4.0
        while time.time() < t_fix:
            command(q + bias); time.sleep(0.15); meas = read()
            err = q - meas
            if np.abs(err).max() < a.settle_tol:
                break
            bias = np.clip(bias + 0.6 * err, -0.25, 0.25)
        t_end = time.time() + max(pause, 0.3)
        while time.time() < t_end:
            command(q + bias); meas = read(); time.sleep(0.05)
        p = fk(meas)[0]
        err = (p - tgt) * 100
        print(f"{name:9s} reached: actual tip cm {np.round(p * 100, 1).tolist()}  model error vs target "
              f"{np.round(err, 1).tolist()} cm  joint lag {np.round(meas - q, 3).tolist()}", flush=True)
        if pause:
            results.append({"corner": name, "target_cm": (tgt * 100).round(2).tolist(), "fk_cm": (p * 100).round(2).tolist(),
                            "q_cmd": q.round(4).tolist(), "q_meas": meas.round(4).tolist()})
        cur = q; carry = bias  # start the next segment from the corrected command
except KeyboardInterrupt:
    hold_here("interrupted")
json.dump(results, open(os.path.join(HERE, "hover_results.json"), "w"), indent=1)
print("DONE: holding 12 cm above the last corner", flush=True)
os._exit(0)
