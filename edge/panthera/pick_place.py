"""Pick one detected part and drop it in the bin.

    python pick_place.py --parts parts.json --id 2 [--drop-px u,v] [--dry-run]

Steps: open jaws -> 12 cm above part (jaws rotated across the part's long axis) -> slow descent
to grasp height -> close with a torque cap -> check the jaws stopped on something -> lift ->
travel high -> above bin -> open -> back up. Uses the same IK / closed-loop settle / clearance
checks as hover_test.py. Ends holding above the bin.
"""
import argparse, json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kinematics import fk, ik_position, CHAIN, _rot, gravity_torque, ik_low_torque

ap = argparse.ArgumentParser()
ap.add_argument("--parts")
ap.add_argument("--id", type=int)
ap.add_argument("--park", action="store_true", help="only move to the park pose (out of the camera's view of pad and box)")
ap.add_argument("--drop", help="bin drop point in table cm x,y (default: from parts.json bins)")
ap.add_argument("--dry-run", action="store_true")
ap.add_argument("--place-only", action="store_true", help="part already in the jaws: just carry it to the drop point")
ap.add_argument("--start", help="joint angles for a dry run without the arm")
ap.add_argument("--grasp-z", type=float, default=1.2, help="cm above the pad surface for the jaw tips")
ap.add_argument("--above", type=float, default=12.0)
ap.add_argument("--travel", type=float, default=24.0, help="cm, height for the trip to the bin")
ap.add_argument("--drop-z", type=float, default=20.0)
ap.add_argument("--speed", type=float, default=0.3)
ap.add_argument("--open", type=float, default=1.5, help="J7 rad when open (0 = closed, ~1.97 = full)")
ap.add_argument("--squeeze", type=float, default=0.2, help="J7 torque cap when closing (0.5 deformed the jaws)")
ap.add_argument("--hold", type=float, default=0.15, help="J7 torque cap while carrying")
ap.add_argument("--keepout", action="append", default=["18,47,1,19,7", "15,30,-20,-9,200"])
a = ap.parse_args()

CAP = {1: 1.5, 2: 6.0, 3: 6.0, 4: 2.5, 5: 1.0, 6: 1.5}
IDS = [1, 2, 3, 4, 5, 6]
tf = json.load(open(os.path.join(HERE, "table_frame.json")))
Rt = np.array(tf["R_table_to_base"]); tt = np.array(tf["t_table_to_base_cm"]); z0 = tf["table_z_cm"]
# park: arm curled up behind its base, clear of pad and box in the overhead view (gravity load ~0.35 of caps)
# park: arm held high (fingers >=28 cm up) just outside the pad's near edge; from above it covers neither
# pad nor box. Chosen by search with finger geometry included (the old curl-behind-base park put the
# fingers into the table and its swing crossed the tray keep-out).
PARK = np.array([0.0, 0.7, 1.6, -0.75, 0.0, 0.0])
if a.park:
    vis = {"parts": [], "bins": []}
else:
    if a.parts is None or a.id is None:
        sys.exit("--parts and --id are required unless --park")
    vis = json.load(open(a.parts))
    part = next(p for p in vis["parts"] if p["id"] == a.id)
if a.park:
    drop_t = None
elif a.drop:
    drop_t = np.array([float(v) for v in a.drop.split(",")])
else:
    drop_t = np.array(vis["bins"][0]["table_cm"])


def to_base(xy_t, z_cm):
    return np.r_[Rt @ np.asarray(xy_t, float) + tt, z_cm] / 100


def solve(target, j6=0.0, seed=None):
    yaw = np.arctan2(target[1], target[0])
    seeds = ([seed] if seed is not None else []) + [[yaw, 1.2, 0.6, -0.4, 0, 0], [yaw, 0.6, 0.2, -0.5, 0, 0],
                                                    [yaw, 1.6, 0.9, -0.4, 0, 0], [yaw, 2.2, 2.0, -0.5, 0, 0]]
    sols = []
    for s in seeds:
        s = np.array(s, float); s[4] = 0; s[5] = j6
        q, e = ik_position(target, s, fix=(4, 5), iters=600, down=0.05)
        if e < 0.002:
            sols.append((-fk(q)[1][2, 0], np.abs(q - np.asarray(seeds[0])).sum(), q))
    if not sols:
        sys.exit(f"IK failed for {np.round(target * 100, 1)} cm")
    sols.sort(key=lambda s: (round(s[0], 1), s[1]))
    return sols[0][2]


def j6_across(q, long_axis_deg_table):
    """J6 so the jaw closing direction (tool y) is perpendicular to the part's long axis."""
    ang = np.radians(long_axis_deg_table)
    long_b = Rt @ np.array([np.cos(ang), np.sin(ang)])
    best = None
    for j6 in np.linspace(-np.pi / 2, np.pi / 2, 181):
        qq = np.array(q, float); qq[5] = j6
        y = fk(qq)[1][:2, 1]
        score = abs(np.dot(y / (np.linalg.norm(y) + 1e-9), long_b))  # 0 = perpendicular
        if best is None or score < best[0]:
            best = (score, j6)
    return best[1]


def points(q):
    p, Rm, i, out = np.zeros(3), np.eye(3), 0, []
    for c in CHAIN:
        p = p + Rm @ c["xyz"]; Rm = Rm @ c["R"]
        if c["type"] == "revolute":
            Rm = Rm @ _rot(c["axis"], q[i]); i += 1
        out.append(p.copy())
    return np.array(out)


BOXES = [[float(v) for v in b.split(",")] for b in a.keepout]
# the bin's walls: its bbox (table cm) up to 12 cm, except we always cross it from above
_binj = os.path.join(HERE, "bin.json") if "HERE" in globals() else os.path.join(os.path.dirname(os.path.abspath(__file__)), "bin.json")
_bb = vis["bins"][0]["bbox_table_cm"] if vis.get("bins") else (json.load(open(_binj))["interior_table_cm"] if os.path.exists(_binj) else None)
if _bb:
    x0, x1, y0, y1 = _bb
    cs = [Rt @ np.array(c) + tt for c in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))]
    BOXES.append([min(c[0] for c in cs), max(c[0] for c in cs), min(c[1] for c in cs), max(c[1] for c in cs), 12])


# jaw fingers (URDF gripper_L/R: +-4.1 cm along tool y when fully open, ~1.5 cm thick, ~6.6 cm long
# back from the tip). Sampled at full opening, conservatively.
_FINGER = np.array([[dx, sy * 0.045, sz * 0.015] for dx in (-0.066, -0.033, 0.0) for sy in (-1, 1) for sz in (-1, 1)])


def fingers(q):
    tip, Rm = fk(q)
    return (tip + _FINGER @ Rm.T) * 100


def clearance(qa, qb, allow_low=False):
    low = 1e9
    for s in np.linspace(0, 1, 60):
        q = qa + (qb - qa) * s
        P = points(q)[2:] * 100
        P = np.vstack([P, (P[1:] + P[:-1]) / 2, fingers(q)])
        low = min(low, P[:, 2].min() - z0)
        for bx0, bx1, by0, by1, bz1 in BOXES:
            if ((P[:, 0] > bx0) & (P[:, 0] < bx1) & (P[:, 1] > by0) & (P[:, 1] < by1) & (P[:, 2] < bz1)).any():
                return -1.0
    return low


def connect(qa, qb, need=1.5):
    """Waypoints from qa to qb (excluding qa): direct if clear, else through one searched intermediate pose."""
    if clearance(qa, qb) >= need:
        return [qb]
    # if we start low (e.g. fingers already near the table), the first leg only has to not get worse
    start_cl = clearance(qa, qa)
    need_first = min(need, start_cl - 0.3)
    best = None
    for j2 in np.linspace(0.6, 2.2, 9):
        for j3 in np.linspace(0.1, 2.4, 9):
            for j4 in np.linspace(-1.2, 1.4, 8):
                for j1 in {round(float(qa[0]), 3), round(float(qb[0]), 3)}:
                    mid = np.array([j1, j2, j3, j4, 0.0, qb[5]])
                    if np.max(np.abs(gravity_torque(mid)) / CAPS) > 0.7:
                        continue
                    c1, c2 = clearance(qa, mid), clearance(mid, qb)
                    c = min(c1 - need_first + need, c2)
                    if c1 >= need_first and c2 >= need and c1 != -1:
                        score = c - 0.5 * (np.abs(mid - qa).sum() + np.abs(qb - mid).sum())
                        if best is None or score > best[0]:
                            best = (score, mid)
    return [best[1], qb] if best else [qb]


# ---------- plan ----------
def plan_part():
    global pt, q_above, q_grasp, q_lift, q_bin, q_drop, q_via, j6
    pt = part["table_cm"]
    above_p = to_base(pt, z0 + a.above)
    grasp_p = to_base(pt, z0 + a.grasp_z)
    q_above = solve(above_p)
    j6 = j6_across(q_above, part["long_axis_deg"])
    q_above = solve(above_p, j6, q_above)
    q_grasp = solve(grasp_p, j6, q_above)
    q_lift = solve(to_base(pt, z0 + a.travel), j6, q_above)
    lt = ik_low_torque(to_base(drop_t, z0 + a.drop_z), CAPS)
    if lt is None:
        sys.exit("bin drop point unreachable")
    q_bin = q_drop = lt[1]  # drop from this height; gripper may be tilted
    # via point: halfway between part and bin, high, low-torque pose -> keeps the swing above the bin walls
    mid_t = (np.asarray(pt, float) + drop_t) / 2
    lm = ik_low_torque(to_base(mid_t, z0 + 28), CAPS)
    q_via = lm[1] if lm else q_bin


CAPS = np.array([CAP[i] for i in IDS])
if not a.park:
    plan_part()

if a.start:
    q_now = np.array([float(v) for v in a.start.split(",")]); robot = None
else:
    from arm_common import open_robot
    robot, m = open_robot(IDS + [7])

    def read():
        # with 7 motors on the bus, states read too soon after a command come back stale
        time.sleep(0.03)
        robot.send_get_motor_state_cmd(); robot.motor_send_cmd(); time.sleep(0.03)
        q = np.array([float(m[i].get_current_motor_state().position) for i in IDS])
        if np.abs(q).max() > 50:
            print("ERR motor not responding", q, flush=True); os._exit(5)
        return q
    q_now = read()

if a.park and np.abs(q_now - PARK)[:4].max() < 0.15:
    print("already parked", flush=True); os._exit(0)
if a.park:
    path = connect(q_now, PARK)
    steps = [("park prep", w, False) for w in path[:-1]] + [("park", PARK, False)]
else:
  steps = [("above part", q_above, False), ("down to grasp", q_grasp, True), ("GRIP", None, None),
         ("lift", q_lift, True), ("via (high)", q_via, False), ("over bin", q_bin, False), ("down to drop", q_drop, False),
         ("RELEASE", None, None), ("up", q_bin, False)]
pre_via = False
if not a.park:
  pre_via = clearance(q_now, q_above) < 1.5 and not a.place_only
if pre_via:  # e.g. starting over the bin: go up and across first
    steps.insert(0, ("via (start)", q_via, False))
if not a.park and steps[0][0] != "via (start)" and clearance(q_now, steps[0][1]) < 1.5:
    steps = [("approach prep", w, False) for w in connect(q_now, steps[0][1])[:-1]] + steps
if a.place_only:
    steps = steps[4:]  # via, over bin, drop, release, up
if not a.park:
  print(f"part #{part['id']} {part['color']} at table {pt} cm, {part['length_cm']}x{part['width_cm']} cm, "
      f"long axis {part['long_axis_deg']} deg -> J6 {np.degrees(j6):+.0f} deg; bin drop at table {np.round(drop_t, 1).tolist()}", flush=True)
prev, ok = q_now, True
for name, q, low in steps:
    if q is None:
        print(f"  {name}", flush=True); continue
    cl = clearance(prev, q)
    tr = max(float(np.max(np.abs(gravity_torque(prev + (q - prev) * u)) / CAPS)) for u in np.linspace(0, 1, 15))
    first_ok = prev is q_now and cl >= clearance(q_now, q_now) - 0.3 and cl != -1  # leaving a low start
    bad = cl == -1 or ((cl < 1.5 and not low) or cl < 0.0) and not first_ok or tr > 0.85
    ok &= not bad
    print(f"  {name:14s} tip cm {np.round(fk(q)[0] * 100, 1).tolist()}  q {np.round(q, 3).tolist()}  clearance {cl:5.1f}  torque {tr:.2f}"
          + ("   <-- BLOCKED" if bad else ""), flush=True)
    prev = q
if not ok:
    print("ABORT: plan blocked", flush=True); os._exit(3)
if a.dry_run or robot is None:
    print("dry run, no motion", flush=True); os._exit(0)


# ---------- execute ----------
g = m[7]
j7_cmd = [float(g.get_current_motor_state().position)]
j7_cap = [0.5]


def command(q):
    for k, i in enumerate(IDS):
        m[i].pos_vel_MAXtqe(float(q[k]), 0.6, CAP[i])
    g.pos_vel_MAXtqe(j7_cmd[0], 0.8, j7_cap[0])
    robot.motor_send_cmd()


def j7():
    s = g.get_current_motor_state(); return float(s.position), float(s.torque)


def hold_here(msg):
    command(read()); print(msg, flush=True); os._exit(4)


def move(q_to, speed):
    global cur, bias
    dur = max(np.abs(q_to - cur).max() / speed, 0.5); n = max(int(dur / 0.09), 3)  # one loop ~0.09 s
    for s in range(1, n + 1):
        ref = cur + (q_to - cur) * (s / n)
        command(ref + bias * (1 - s / n)); meas = read()
        lag = np.abs(meas - ref).max()
        if lag > 0.25:
            hold_here(f"ABORT: joint {int(np.argmax(np.abs(meas - ref))) + 1} lag {lag:.2f} rad")
    bias = np.zeros(6); t_fix = time.time() + 4
    while time.time() < t_fix:
        command(q_to + bias); time.sleep(0.15); meas = read()
        err = q_to - meas
        if np.abs(err).max() < 0.01:
            break
        bias = np.clip(bias + 0.6 * err, -0.25, 0.25)
    cur = q_to
    return meas


def gripper_to(target, cap, wait=3.5):
    """Drive J7 toward target; return (pos, torque, reached). Stops early once at the target,
    or once it has stalled (no motion for 0.5 s) after at least 1 s."""
    j7_cmd[0], j7_cap[0] = target, cap
    t0 = time.time(); hist = []
    while time.time() - t0 < wait:
        command(cur + bias); read(); p, tq = j7(); hist.append((time.time(), p))
        if abs(p - target) < 0.04:
            return p, tq, True
        recent = [x for t_, x in hist if t_ > time.time() - 0.5]
        if time.time() - t0 > 1.0 and len(recent) > 3 and np.ptp(recent) < 0.005:
            return p, tq, False
    p, tq = j7(); return p, tq, abs(p - target) < 0.04


cur, bias = q_now, np.zeros(6)
if a.park:
    try:
        for name, q, _ in steps:
            meas = move(q, 0.3); print(f"{name}: done", flush=True)
    except KeyboardInterrupt:
        hold_here("interrupted")
    print("DONE: parked", flush=True); os._exit(0)
if a.place_only:
    read(); p7, _ = j7(); j7_cmd[0], j7_cap[0] = p7 - 0.02, a.hold  # hold gently at contact
    try:
        move(q_via, a.speed); move(q_bin, a.speed); move(q_drop, 0.2)
        p7, _, _ = gripper_to(a.open, 0.5); print(f"released at J7 {p7:+.2f}", flush=True)
        move(q_bin, 0.3)
    except KeyboardInterrupt:
        hold_here("interrupted")
    print("DONE: placed, holding above the drop point", flush=True)
    os._exit(0)
try:
    p7, _, okp = gripper_to(a.open, 0.5)
    print(f"jaws open at J7 {p7:+.2f}", flush=True)
    if not okp:
        hold_here("ABORT: jaws did not open")
    if pre_via:
        move(q_via, a.speed)
    meas = move(q_above, a.speed); print(f"above part: tip {np.round(fk(meas)[0] * 100, 1).tolist()}", flush=True)
    meas = move(q_grasp, 0.15); print(f"at grasp height: tip {np.round(fk(meas)[0] * 100, 1).tolist()}", flush=True)
    p7, tq7, reached = gripper_to(-0.2, a.squeeze)
    thick = (not reached) and p7 > 0.15
    if p7 > a.open - 0.2:
        print("  warning: jaws stopped almost fully open -> probably hit the top of the part, not its sides", flush=True)
    print(f"GRIP: jaws stopped at J7 {p7:+.2f} (torque {tq7:+.2f}) -> "
          f"{'holding a thick part' if thick else 'closed to the stop (thin part or empty: camera will check)'}", flush=True)
    j7_cmd[0], j7_cap[0] = p7 - 0.02, a.hold  # hold at contact, low force: don't keep crushing
    meas = move(q_lift, 0.2)
    # held-or-not probe: ask the jaws to close 0.3 rad further. A part blocks them; empty jaws move.
    read(); p7b, _ = j7()
    j7_cmd[0], j7_cap[0] = p7b - 0.3, a.squeeze
    t_p = time.time()
    while time.time() - t_p < 1.0:
        command(cur + bias); read()
    p7c, tq7c = j7()
    held = (p7b - p7c) < 0.1 and p7c > 0.1
    j7_cmd[0], j7_cap[0] = p7c - 0.02, a.hold
    print(f"lifted: probe J7 {p7b:+.2f} -> {p7c:+.2f} -> {'HOLDING' if held else 'EMPTY: part not in the jaws'}", flush=True)
    if not held:
        gripper_to(a.open, 0.5)
        print("missed: jaws reopened, stopping above the part", flush=True)
        os._exit(6)
    move(q_via, a.speed); move(q_bin, a.speed); move(q_drop, 0.2)
    p7, _, _ = gripper_to(a.open, 0.5); print(f"released at J7 {p7:+.2f}", flush=True)
    move(q_bin, 0.3)
except KeyboardInterrupt:
    hold_here("interrupted")
print("DONE: holding above the bin", flush=True)
os._exit(0)
