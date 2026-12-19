"""Workcell model + flat-gripper planning (the gripper stays level the whole time).

Idea (from the team): a printer bed sits under a gantry, so a vertical top-down grasp does not fit.
Keep the gripper LEVEL (tool x horizontal, jaws closing horizontally), slide in from the open
front under the beam, grip, lift ~1 cm to peel the part off the bed, pull straight out, rise, carry
over to the bin still level, release. A level gripper also keeps the arm low and out of the
overhead camera's view of the bed.

    python workcell.py scan            # where on the bed can we grasp flat? (reach, torque, wrist height)
    python workcell.py plan X Y [H]    # plan for a part at table (X, Y) cm, part height H cm -> plan.json

All coordinates: table cm (see workcell.json). Joint states: radians, J1..J6.
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kinematics import fk, CHAIN, REVOLUTE, _rot, gravity_torque

WC = json.load(open(os.path.join(HERE, "workcell.json")))
TF = json.load(open(os.path.join(HERE, "table_frame.json")))
RT = np.array(TF["R_table_to_base"]); TT = np.array(TF["t_table_to_base_cm"]); Z0 = TF["table_z_cm"]
CAPS = np.array([1.5, 6.0, 6.0, 2.5, 1.0, 1.5])
LO = np.array([c["lower"] for c in REVOLUTE]); HI = np.array([c["upper"] for c in REVOLUTE])
WRIST_R = 4.0   # cm, rough radius of the J4/J5/J6 housings (no meshes here): they must stay this far above the table
FINGER_HALF = 1.5  # cm, half thickness of a finger across the closing direction
PALM_R = 3.0       # cm, rough radius of the gripper palm (J6 -> where the fingers start)


def t2b(p):
    """table cm (x, y, z) -> base metres"""
    p = np.asarray(p, float)
    return np.r_[RT @ p[:2] + TT, p[2] + Z0 * 0] / 100  # table z is measured from the table, base z too


def b2t(p):
    p = np.asarray(p, float) * 100
    return np.r_[RT.T @ (p[:2] - TT), p[2]]


def joint_points(q):
    """base-frame cm of each joint origin + tip"""
    p, Rm, i, out = np.zeros(3), np.eye(3), 0, []
    for c in CHAIN:
        p = p + Rm @ c["xyz"]; Rm = Rm @ c["R"]
        if c["type"] == "revolute":
            Rm = Rm @ _rot(c["axis"], q[i]); i += 1
        out.append(p.copy())
    return np.array(out) * 100


def flat_frame(approach_b):
    """Target tool rotation: x = horizontal approach direction, y = horizontal (jaws close sideways), z = up."""
    a = np.array([approach_b[0], approach_b[1], 0.0]); a /= np.linalg.norm(a)
    z = np.array([0, 0, 1.0]); y = np.cross(z, a)
    return np.column_stack([a, y, z])


def _flat_err(R, a):
    """What 'flat' means: the gripper axis (tool x) points along the horizontal approach a,
    and the jaws close horizontally (tool y has no vertical part). 4 numbers, all 0 when flat."""
    return np.r_[np.cross(R[:, 0], a), R[2, 1]]


def flat_angle_deg(R, a):
    """angle between tool x and a (deg) and tilt of the jaw axis (deg)"""
    ax = np.degrees(np.arccos(np.clip(R[:, 0] @ a, -1, 1)))
    return float(ax), float(np.degrees(np.arcsin(np.clip(abs(R[2, 1]), 0, 1))))


def ik_flat(target_b, approach_b, q0, iters=300, w_rot=0.08):
    """Damped least squares on position + 'flat gripper' orientation."""
    a = np.array([approach_b[0], approach_b[1], 0.0]); a /= np.linalg.norm(a)
    q = np.clip(np.array(q0, float), LO, HI); h = 1e-6
    for _ in range(iters):
        p, R = fk(q)
        e = np.r_[target_b - p, w_rot * _flat_err(R, a)]
        if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < w_rot * 0.005 and R[:, 0] @ a > 0:
            break
        J = np.zeros((7, 6))
        for i in range(6):
            dq = q.copy(); dq[i] += h
            pd, Rd = fk(dq)
            J[:3, i] = (pd - p) / h
            J[3:, i] = -w_rot * (_flat_err(Rd, a) - _flat_err(R, a)) / h
        dqs = J.T @ np.linalg.solve(J @ J.T + 0.03 ** 2 * np.eye(7), e)
        q = np.clip(q + dqs, LO, HI)
    p, R = fk(q)
    ax, tilt = flat_angle_deg(R, a)
    return q, float(np.linalg.norm(target_b - p) * 100), max(ax, tilt)


SEEDS = [[0, 1.2, 1.2, 0.0, 0, 0], [0, 0.9, 0.6, 0.3, 0, 0], [0, 1.5, 1.8, -0.3, 0, 0], [0, 0.6, 0.3, 0.3, 0, 0],
         [0, 1.8, 2.4, -0.6, 0, 0], [0, 1.2, 1.2, 0.0, 0, 1.57], [0, 1.0, 1.6, 1.0, 0, 0]]


_BANK = None


def flat_bank(n=300000):
    """Random joint states whose gripper is level (tool x and jaw axis within ~6 deg of horizontal).
    Used as IK starting points: plain seeds fall into the folded-arm local minimum."""
    global _BANK
    if _BANK is None:
        path = os.path.join(os.environ.get("TMPDIR", "/tmp"), "flat_bank_v2.npz")
        if os.path.exists(path):
            _BANK = dict(np.load(path))
        else:
            rng = np.random.default_rng(0); Q, P, X = [], [], []
            for _ in range(n):
                q = rng.uniform(LO, HI); q[5] = 0
                p, R = fk(q)
                if abs(R[2, 0]) < 0.1 and abs(R[2, 1]) < 0.1:
                    Q.append(q); P.append(p); X.append(R[:2, 0] / np.linalg.norm(R[:2, 0]))
            Q = np.array(Q)
            dz = np.array([joint_points(q)[3:6, 2].min() - fk(q)[0][2] * 100 for q in Q])
            _BANK = dict(q=Q, p=np.array(P), x=np.array(X), dz=dz)
            np.savez(path, **_BANK)
    return _BANK


def solve_flat(p_table, approach_table, seed=None, restarts=10):
    """Best level-gripper solution for a tip at p_table (cm) heading along approach_table (xy).
    Bounded least squares from several starts (bank seeds near the target + random); prefers
    low gravity load, the wrist housing not hanging below the gripper axis, and (with a seed)
    staying close to it for smooth paths."""
    from scipy.optimize import least_squares
    tb = t2b(p_table) * 100; a = RT @ np.asarray(approach_table, float); a = np.r_[a / np.linalg.norm(a), 0]

    def res(q):
        p, R = fk(q)
        return np.r_[p * 100 - tb, 30 * _flat_err(R, a)]

    B = flat_bank(); ab2 = a[:2]
    d = np.linalg.norm(B["p"] * 100 - tb, axis=1) / 10 + np.linalg.norm(B["x"] - ab2, axis=1) + 0.5 * (B["dz"] < -1)
    starts = ([np.asarray(seed, float)] if seed is not None else []) + [B["q"][i] for i in np.argsort(d)[:restarts]]
    rng = np.random.default_rng(1)
    starts += [rng.uniform(LO, HI) for _ in range(3 if seed is None else 0)]
    best = None
    for s0 in starts:
        try:
            r = least_squares(res, np.clip(s0, LO + 1e-6, HI - 1e-6), bounds=(LO, HI), xtol=1e-8, max_nfev=200)
        except Exception:
            continue
        q = r.x; p, R = fk(q)
        ep = float(np.linalg.norm(p * 100 - tb)); ax, tilt = flat_angle_deg(R, a)
        if ep > 0.3 or max(ax, tilt) > 3.0:
            continue
        tau = float(np.max(np.abs(gravity_torque(q)) / CAPS))
        wrist_z = float(joint_points(q)[3:6, 2].min())
        below = max(0.0, tb[2] - wrist_z - 1.0)
        cost = tau + 0.15 * below + (0 if seed is None else 0.3 * np.abs(q - np.asarray(seed)).sum())
        if best is None or cost < best["cost"]:
            best = dict(q=q, tau=tau, wrist_z=wrist_z, err_cm=ep, err_deg=max(ax, tilt), cost=cost)
    return best


def scan():
    pr = WC["printer"]; cx, cy = pr["bed_center"]; sx, sy = pr["bed_size"]
    print(f"flat grasp from the front (approach +Y), tip at part mid-height; bed {sx}x{sy} at {pr['bed_center']}")
    print("   x\\y  " + "  ".join(f"{y:7.1f}" for y in np.linspace(cy - sy / 2 + 2, cy + sy / 2 - 2, 4)))
    for x in np.linspace(cx - sx / 2 + 2, cx + sx / 2 - 2, 5):
        row = []
        for y in np.linspace(cy - sy / 2 + 2, cy + sy / 2 - 2, 4):
            for h in (2.0,):
                r = solve_flat([x, y, pr["bed_top_z"] + h / 2 + 0.3], [0, 1])
                row.append("   ---  " if r is None else f"{r['tau']:.2f}/{r['wrist_z']:2.0f}")
        print(f"  {x:5.1f}  " + "  ".join(row))
    print("cell = worst joint torque / cap  /  lowest wrist joint height (cm). --- = no flat solution")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "scan":
        scan()


# ---------------------------------------------------------------- obstacles
def obstacles():
    """Axis-aligned boxes in table cm: (name, x0, x1, y0, y1, z0, z1)."""
    pr = WC["printer"]; cx, cy = pr["bed_center"]; sx, sy = pr["bed_size"]; b = pr["bed_top_z"]
    ob = [("bed", cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, -1, b),
          ("column", *pr["column"]["x"], *pr["column"]["y"], -1, pr["column"]["z_top"]),
          ("beam", *pr["beam_x"], *pr["beam_y"], *pr["beam_z"])]
    x0, x1, y0, y1 = WC["bin"]["interior"]; h = WC["bin"]["wall_top_z"]; t = 0.5
    ob += [("bin wall S", x0 - t, x1 + t, y0 - t, y0, -1, h), ("bin wall N", x0 - t, x1 + t, y1, y1 + t, -1, h),
           ("bin wall W", x0 - t, x0, y0, y1, -1, h), ("bin wall E", x1, x1 + t, y0, y1, -1, h)]
    return ob


_FING = np.array([[dx, sy * 0.045, sz * FINGER_HALF / 100] for dx in (-0.066, -0.033, 0.0)
                  for sy in (-1, 1) for sz in (-1, 1)])


def body_points(q):
    """(points table cm, radius cm) along the arm from the elbow out, plus the fingers."""
    P = np.array([b2t(p / 100) for p in joint_points(q)])
    pts, rad = [], []
    for i in range(2, len(P) - 1):          # links from J3 to J6 (sampled), radius ~4 cm
        last = i == len(P) - 2              # J6 -> fingertip: thick palm only up to where the fingers start
        for u in (np.linspace(0, 0.6, 4) if last else np.linspace(0, 1, 5)):
            pts.append(P[i] + (P[i + 1] - P[i]) * u); rad.append(3.0 if last else (4.0 if i >= 4 else 4.5))
    tip, R = fk(q)
    for f in tip + _FING @ R.T:             # fingers: thin
        pts.append(b2t(f)); rad.append(0.4)
    return np.array(pts), np.array(rad)


def collisions(q, ignore=()):
    pts, rad = body_points(q); hits = []
    if (pts[:, 2] - rad < -0.2).any():
        hits.append(f"table ({(pts[:, 2] - rad).min():.1f} cm)")
    for name, x0, x1, y0, y1, z0, z1 in obstacles():
        if name in ignore:
            continue
        inside = ((pts[:, 0] > x0 - rad) & (pts[:, 0] < x1 + rad) & (pts[:, 1] > y0 - rad) &
                  (pts[:, 1] < y1 + rad) & (pts[:, 2] > z0 - rad) & (pts[:, 2] < z1 + rad))
        if inside.any():
            hits.append(name)
    return hits


# ---------------------------------------------------------------- planner
def _rotz(v, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _exit_dist(xy, back, rect, margin):
    """distance from xy along `back` until outside rect (x0,x1,y0,y1) plus margin"""
    for d in np.arange(0, 80, 0.5):
        p = xy + back * d
        if not (rect[0] <= p[0] <= rect[1] and rect[2] <= p[1] <= rect[3]):
            return d + margin
    return 80


def _segment(q0, p0, p1, a, n, ignore=()):
    """Straight tip line p0->p1 (table cm), gripper level along a. Returns joint list or (None, why)."""
    qs, q = [], q0
    for u in np.linspace(0, 1, n)[1:]:
        p = p0 + (p1 - p0) * u
        tb = t2b(p); ab = RT @ a
        qn, ep, er = ik_flat(tb, ab, q, iters=80)
        if ep > 0.3 or er > 3.0:
            r = solve_flat(p, a, seed=q)
            if r is None:
                return None, f"no level pose at {np.round(p, 1).tolist()}"
            qn = r["q"]
        if np.abs(qn - q).max() > 0.35:
            return None, f"joint jump {np.abs(qn - q).max():.2f} rad near {np.round(p, 1).tolist()}"
        tau = float(np.max(np.abs(gravity_torque(qn)) / CAPS))
        if tau > 0.85:
            return None, f"torque {tau:.2f} near {np.round(p, 1).tolist()}"
        hit = collisions(qn, ignore)
        if hit:
            return None, f"collision with {', '.join(hit)} near {np.round(p, 1).tolist()}"
        qs.append(qn); q = qn
    return qs, ""


def plan(part_xy, part_h=2.0, verbose=True):
    pr, G = WC["printer"], WC["grasp"]; b = pr["bed_top_z"]
    cx, cy = pr["bed_center"]; sx, sy = pr["bed_size"]
    bed = (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)
    # level gripper: the palm (r ~3 cm, rough - no meshes here) hangs below the finger line, so the
    # fingers must run >= PALM_R above the bed; parts shorter than that are gripped near their top
    zg = b + max(part_h / 2, PALM_R + 0.2)
    if part_h < PALM_R + 0.2 and verbose:
        print(f"  note: part {part_h} cm tall; fingers run {zg - b:.1f} cm above the bed (palm clearance)")
    x0, x1, y0, y1 = WC["bin"]["interior"]; binc = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
    z_rel = WC["bin"]["wall_top_z"] + G["release_above_wall_cm"]
    best = None
    for th in G["approach_fan_deg"]:
        a = _rotz(np.array([0.0, 1.0]), th); a /= np.linalg.norm(a)
        grasp = np.r_[part_xy, zg]
        L = _exit_dist(np.asarray(part_xy, float), -a, bed, G["standoff_cm"])
        pre = grasp - np.r_[a * L, 0]
        lift = grasp + [0, 0, G["lift_cm"]]
        out = pre + [0, 0, G["lift_cm"]]
        tz = G.get("transport_z") or out[2]
        tz = max(tz, WC["bin"]["wall_top_z"] + G["release_above_wall_cm"])
        up = np.r_[out[:2], tz]
        base_xy = b2t([0, 0, 0])[:2]
        ab = binc - base_xy; ab /= np.linalg.norm(ab)
        over = np.r_[binc, tz]
        rel = np.r_[binc, min(z_rel, tz)]
        r0 = solve_flat(pre, a)
        if r0 is None:
            if verbose: print(f"  {th:+4.0f} deg: no level pose at the standoff point")
            continue
        if collisions(r0["q"]):
            if verbose: print(f"  {th:+4.0f} deg: standoff pose collides with {collisions(r0['q'])}")
            continue
        legs = [("insert", pre, grasp, a, ()), ("peel (lift)", grasp, lift, a, ()), ("pull out", lift, out, a, ()),
                ("rise", out, up, a, ())]
        traj, names, q, why = [r0["q"]], ["standoff"], r0["q"], ""
        for name, p0, p1, aa, ign in legs:
            if np.linalg.norm(p1 - p0) < 0.05:
                continue
            n = max(3, int(np.linalg.norm(p1 - p0) / 1.0) + 1)
            qs, why = _segment(q, p0, p1, aa, n, ign)
            if qs is None:
                why = f"{name}: {why}"; break
            traj += qs; names += [name] * len(qs); q = qs[-1]
        if qs is None:
            if verbose: print(f"  {th:+4.0f} deg: {why}")
            continue
        # carry: turn toward the bin while level. Interpolate tip position and heading together.
        n = 24; ok = True
        for k in range(1, n + 1):
            u = k / n
            p = up + (over - up) * u
            head = a * (1 - u) + ab * u; head /= np.linalg.norm(head)
            r = solve_flat(p, head, seed=q)
            if r is None or np.abs(r["q"] - q).max() > 0.35 or r["tau"] > 0.85 or collisions(r["q"]):
                why = "carry to bin: " + ("no level pose" if r is None else
                                          f"jump/torque/collision at {np.round(p, 1).tolist()} {collisions(r['q'])}")
                ok = False; break
            traj.append(r["q"]); names.append("carry"); q = r["q"]
        if ok:
            qs, why = (_segment(q, over, rel, ab, 6) if np.linalg.norm(rel - over) > 0.05 else ([], ""))
            if qs is None:
                ok = False; why = "lower into bin: " + why
            else:
                traj += qs; names += ["lower"] * len(qs)
        if not ok:
            if verbose: print(f"  {th:+4.0f} deg: {why}")
            continue
        tau = max(float(np.max(np.abs(gravity_torque(q_)) / CAPS)) for q_ in traj)
        if verbose: print(f"  {th:+4.0f} deg: OK  {len(traj)} steps, worst torque {tau:.2f}")
        if best is None or tau < best["tau"]:
            best = dict(theta=th, tau=tau, traj=[list(map(float, x)) for x in traj], names=names,
                        tips=[b2t(fk(np.array(x))[0]).round(2).tolist() for x in traj],
                        waypoints={"standoff": pre.tolist(), "grasp": grasp.tolist(), "lift": lift.tolist(),
                                   "out": out.tolist(), "up": up.tolist(), "over_bin": over.tolist(),
                                   "release": rel.tolist()})
    return best


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "plan":
    x, y = float(sys.argv[2]), float(sys.argv[3]); h = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0
    print(f"part at table ({x}, {y}) cm, height {h} cm, bed top {WC['printer']['bed_top_z']} cm")
    res = plan([x, y], h)
    if res is None:
        print("NO PLAN"); sys.exit(1)
    out = os.path.join(HERE, "plan.json")
    json.dump(dict(part=[x, y, h], workcell=WC, obstacles=obstacles(), **res), open(out, "w"))
    print(f"best: approach {res['theta']:+.0f} deg from straight-in, worst torque {res['tau']:.2f} -> {out}")
