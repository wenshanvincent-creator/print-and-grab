"""Forward/inverse kinematics for Panthera-HT from the official URDF (numpy only).

Joint angles use the same convention as our motors (rad, J1..J6). The URDF zero
(all joints 0) is the folded rest pose with J2/J3 at their lower stops.

    python kinematics.py                 # FK of the zero pose and the saved 'work' pose
    python kinematics.py 0 0.5 0.5 0 0 0 # FK of given joints
"""
import json, os, sys
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "../../sim/panthera_description/urdf/Panthera-HT_description_V1.1.0_follower.urdf")
TIP_JOINT = "gripper_center_joint"  # fixed frame between the jaws


def _rot(axis, q):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def _rpy(r, p, y):
    return _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)


def load_chain(path=URDF, tip=TIP_JOINT):
    root = ET.parse(path).getroot()
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    by_name = {j.get("name"): j for j in root.findall("joint")}
    chain, j = [], by_name[tip]
    while j is not None:
        chain.append(j)
        j = joints.get(j.find("parent").get("link"))
    out = []
    for j in reversed(chain):
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz").split()]
        rpy = [float(v) for v in o.get("rpy").split()]
        ax = j.find("axis")
        lim = j.find("limit")
        out.append(dict(name=j.get("name"), type=j.get("type"), xyz=np.array(xyz), R=_rpy(*rpy),
                        axis=[float(v) for v in ax.get("xyz").split()] if ax is not None else None,
                        lower=float(lim.get("lower")) if lim is not None else None,
                        upper=float(lim.get("upper")) if lim is not None else None))
    return out


CHAIN = load_chain()
REVOLUTE = [c for c in CHAIN if c["type"] == "revolute"]


def fk(q, upto=None):
    """Return (position xyz in metres, 3x3 rotation) of the gripper centre in the base frame."""
    T_p, T_R, i = np.zeros(3), np.eye(3), 0
    for c in CHAIN:
        T_p = T_p + T_R @ c["xyz"]
        T_R = T_R @ c["R"]
        if c["type"] == "revolute":
            T_R = T_R @ _rot(c["axis"], q[i]); i += 1
        if upto and c["name"] == upto:
            break
    return T_p, T_R


def ik_position(target, q0, iters=200, tol=1e-4, fix=(), damping=0.05, down=0.0):
    """Damped least-squares IK on position only. `fix` = joint indices (0-based) to keep at q0.
    down > 0 adds a secondary goal in the null space: tilt the gripper axis toward pointing
    straight down (it never trades away position accuracy)."""
    q = np.array(q0, float)
    lo = np.array([c["lower"] for c in REVOLUTE]); hi = np.array([c["upper"] for c in REVOLUTE])
    free = [i for i in range(6) if i not in fix]
    h = 1e-6
    for it in range(iters):
        p, Rt = fk(q)
        e = np.asarray(target) - p
        if np.linalg.norm(e) < tol and (down == 0 or it > iters // 2):
            break
        J = np.zeros((3, 6)); g = np.zeros(6)
        for i in free:
            dq = q.copy(); dq[i] += h
            pd, Rd = fk(dq)
            J[:, i] = (pd - p) / h
            g[i] = -(Rd[2, 0] - Rt[2, 0]) / h  # gradient of "x-axis pointing down"
        Jf = J[:, free]
        Jp = Jf.T @ np.linalg.inv(Jf @ Jf.T + damping**2 * np.eye(3))
        dqf = Jp @ e
        if down:
            dqf += (np.eye(len(free)) - Jp @ Jf) @ (down * g[free])
        q[free] = np.clip(q[free] + dqf, lo[free], hi[free])
    return q, float(np.linalg.norm(np.asarray(target) - fk(q)[0]))


if __name__ == "__main__":
    for c in REVOLUTE:
        print(f"{c['name']}: axis {c['axis']}  limits [{c['lower']:+.2f}, {c['upper']:+.2f}]")
    poses = {"zero": [0] * 6}
    try:
        w = json.load(open(os.path.join(HERE, "poses.json")))["work"]
        poses["work"] = [w[str(i)] for i in range(1, 7)]
    except Exception:
        pass
    if len(sys.argv) == 7:
        poses = {"given": [float(v) for v in sys.argv[1:]]}
    for name, q in poses.items():
        p, R = fk(q)
        print(f"{name:5s} q={np.round(q, 3).tolist()}  tip xyz (m) = {np.round(p, 3).tolist()}  "
              f"tip x-axis = {np.round(R[:, 0], 2).tolist()}")


# ---------- gravity (URDF masses) ----------
def _load_inertia(path=URDF):
    root = ET.parse(path).getroot()
    inert = {}
    for l in root.findall("link"):
        i = l.find("inertial")
        if i is not None:
            inert[l.get("name")] = (float(i.find("mass").get("value")),
                                    np.array([float(v) for v in i.find("origin").get("xyz").split()]))
    return root.findall("joint"), inert


_JOINTS, _INERT = _load_inertia()


def gravity_torque(q, payload_kg=0.05):
    """Static torque (N*m, URDF axis sign) each of J1..J6 must supply to hold pose q."""
    p, Rm, i, axes, com = np.zeros(3), np.eye(3), 0, [], []
    for j in _JOINTS:
        o = j.find("origin"); p = p + Rm @ np.array([float(v) for v in o.get("xyz").split()])
        o_rpy = [float(v) for v in o.get("rpy").split()]
        Rm = Rm @ _rpy(*o_rpy)
        if j.get("type") == "revolute":
            ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
            Rm = Rm @ _rot(ax, q[i]); axes.append((p.copy(), Rm @ ax, i)); i += 1
        c = j.find("child").get("link")
        if c in _INERT:
            m, cc = _INERT[c]; com.append((m, p + Rm @ cc, i))
    com.append((payload_kg, fk(q)[0], 6))
    tau = np.zeros(6)
    for pj, aj, ji in axes:
        for m, c, ci in com:
            if ci > ji:
                tau[ji] -= np.dot(np.cross(c - pj, [0, 0, -9.81 * m]), aj)
    return tau


def ik_low_torque(target, caps, yaw_seed=None, j6=0.0):
    """Position IK choosing, among many solutions, the one with the lowest max(|gravity torque| / cap)."""
    yaw = np.arctan2(target[1], target[0]) if yaw_seed is None else yaw_seed
    best = None
    for j2 in np.linspace(0.6, 2.8, 8):
        for j3 in np.linspace(0.2, 3.4, 8):
            for j4 in (-1.0, 0.0, 1.0):
                q, e = ik_position(target, [yaw, j2, j3, j4, 0, j6], fix=(4, 5), iters=150)
                if e < 0.003:
                    r = float(np.max(np.abs(gravity_torque(q)) / caps))
                    if best is None or r < best[0]:
                        best = (r, q)
    return best
