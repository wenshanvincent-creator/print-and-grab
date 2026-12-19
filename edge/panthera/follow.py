"""Dental follow-light controller (Mac). Eye-in-hand visual servo:
the camera is mounted next to the light, so "keep the mouth at the image centre"
= "keep the light on the mouth". No calibration, no IK.

    # 1) dry run: no arm, prints what it would command
    python -u edge/panthera/follow.py --dry-run
    # 2) real (after joint directions are mapped):
    .venv/bin/python -u edge/panthera/follow.py --yaw 5 --pitch 4 --yaw-sign -1 --pitch-sign 1

Inputs: UDP JSON from edge/pineacam/mouth_stream.py on --port (default 9998).
Safety:
  * Only the yaw and pitch joints are in the robot config. Other joints are never commanded.
  * Targets are clamped to start ± --range rad. Each tick moves at most --max-step rad.
  * No face for > --lost s: hold position. Ctrl-C: hold, then exit (it does NOT go limp,
    which would let the arm drop under gravity; power the arm off to release it).
"""
import argparse, json, os, socket, sys, tempfile, time

ap = argparse.ArgumentParser()
ap.add_argument("--dry-run", action="store_true")
ap.add_argument("--port", type=int, default=9998)
ap.add_argument("--yaw", type=int, default=5, help="motor ID turning left/right (5 = wrist yaw, + = left; 1 = base, + = left)")
ap.add_argument("--pitch", type=int, default=4, help="motor ID tilting up/down (4 = wrist pitch, + = up)")
ap.add_argument("--yaw-sign", type=float, default=-1.0, help="+1/-1: which way reduces image x error")
ap.add_argument("--pitch-sign", type=float, default=1.0)
ap.add_argument("--gain", type=float, default=2.0, help="joint speed (rad/s) per unit image error (error is -0.5..0.5)")
ap.add_argument("--deadband", type=float, default=0.04, help="ignore error below this (fraction of frame)")
ap.add_argument("--max-step", type=float, default=0.016, help="max rad per tick (50 Hz -> 0.8 rad/s, under the 1 rad/s manual max)")
ap.add_argument("--range", type=float, default=0.5, help="max rad away from start pose")
ap.add_argument("--tmax", type=float, default=2.0, help="torque cap; J4 needs 2.0, J5 is fine with 1.0")
ap.add_argument("--lost", type=float, default=0.5)
ap.add_argument("--seconds", type=float, default=0, help="stop (and hold) after this many seconds; 0 = run until Ctrl-C")
ap.add_argument("--calibrate", action="store_true", help="nudge each joint and measure which way the mouth moves in the image, then exit")
ap.add_argument("--open-th", type=float, default=0.0, help="only follow when mouth open ratio >= this")
a = ap.parse_args()

HZ = 50.0
DT = 1.0 / HZ

# ---------- arm ----------
class DryArm:
    def __init__(self): self.q = {a.yaw: 0.0, a.pitch: 0.0}
    def read(self): return dict(self.q)
    def command(self, q): self.q.update(q)
    def hold(self): pass

class RealArm:
    def __init__(self):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from arm_common import open_robot, TMAX
        self.tmax = {i: TMAX[i] for i in (a.yaw, a.pitch)}
        self.r, self.m = open_robot([a.yaw, a.pitch])
    def read(self):
        self.r.send_get_motor_state_cmd(); time.sleep(0.003)
        out = {}
        for mid, mm in self.m.items():
            s = mm.get_current_motor_state()
            if s.fault: raise RuntimeError(f"motor {mid} fault {s.fault}")
            out[mid] = float(s.position)
        return out
    def command(self, q):
        for mid, pos in q.items():
            self.m[mid].pos_vel_MAXtqe(pos, 0.8, self.tmax[mid])
        self.r.motor_send_cmd()
    def hold(self):
        self.command(self.read())

arm = DryArm() if a.dry_run else RealArm()
q0 = arm.read()
if any(abs(v) > 50 for v in q0.values()):
    sys.exit(f"ABORT: motors not responding {q0} (power / CAN channel?)")
target = dict(q0)
print(f"start pose {q0}  yaw=J{a.yaw} pitch=J{a.pitch}  dry_run={a.dry_run}", flush=True)

# ---------- camera input ----------
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", a.port)); sock.setblocking(False)
face, face_t, fps = None, 0.0, 0.0

def clamp(v, lo, hi): return max(lo, min(hi, v))

def mouth_avg(secs):
    while True:  # drop packets queued while the arm was moving
        try: sock.recv(65535)
        except BlockingIOError: break
    xs, ys, t0 = [], [], time.time()
    while time.time() - t0 < secs:
        try:
            m = json.loads(sock.recv(65535))
        except BlockingIOError:
            time.sleep(0.005); continue
        if m["face"]:
            xs.append(m["face"]["mouth"][0]); ys.append(m["face"]["mouth"][1])
    return (sum(xs) / len(xs), sum(ys) / len(ys), len(xs)) if xs else (None, None, 0)

def settle(q, secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        arm.command(q); time.sleep(DT)

if a.calibrate:
    D = 0.12
    for mid, axis in ((a.yaw, 0), (a.pitch, 1)):
        settle(q0, 0.5); before = mouth_avg(1.0)
        q = dict(q0); q[mid] += D; settle(q, 1.2); after = mouth_avg(1.0)
        settle(q0, 1.2)
        if before[2] < 5 or after[2] < 5:
            print(f"J{mid}: not enough face frames ({before[2]}, {after[2]})", flush=True); continue
        d = after[axis] - before[axis]
        # we want +error (mouth right/below centre) to move the mouth back toward centre: sign = -sign(d)
        print(f"J{mid} +{D} rad moved mouth {'x' if axis == 0 else 'y'} by {d:+.1f} px "
              f"=> use --{'yaw' if axis == 0 else 'pitch'}-sign {-1 if d > 0 else 1}", flush=True)
    settle(q0, 0.5)
    os._exit(0)

last_print = 0.0
t_start = time.time()
try:
    while True:
        t = time.time()
        if a.seconds and t - t_start > a.seconds:
            print("time up: holding position", flush=True); arm.hold(); break
        while True:  # drain to the newest packet
            try:
                msg = json.loads(sock.recv(65535))
            except BlockingIOError:
                break
            fps = msg["fps"]
            if msg["face"] and msg["face"]["open"] >= a.open_th:
                face, face_t, W, H = msg["face"], t, msg["w"], msg["h"]
        tracking = face is not None and t - face_t < a.lost
        ex = ey = 0.0
        if tracking:
            ex = (face["mouth"][0] - W / 2) / W   # -0.5..0.5, + = mouth right of centre
            ey = (face["mouth"][1] - H / 2) / H   # + = mouth below centre
            for mid, err, sign in ((a.yaw, ex, a.yaw_sign), (a.pitch, ey, a.pitch_sign)):
                if abs(err) < a.deadband:
                    continue
                step = clamp(sign * a.gain * err * DT, -a.max_step, a.max_step)
                target[mid] = clamp(target[mid] + step, q0[mid] - a.range, q0[mid] + a.range)
        arm.command(target)
        if t - last_print > 0.5:
            last_print = t
            state = "TRACK" if tracking else "hold "
            print(f"{state} cam={fps:4.1f}fps err=({ex:+.2f},{ey:+.2f}) "
                  f"target J{a.yaw}={target[a.yaw]:+.3f} J{a.pitch}={target[a.pitch]:+.3f}", flush=True)
        time.sleep(max(0.0, DT - (time.time() - t)))
except KeyboardInterrupt:
    print("stopping: holding position", flush=True)
    arm.hold()
os._exit(0)
