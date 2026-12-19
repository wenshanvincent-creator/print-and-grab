"""Stepped speed test on ONE motor: back-and-forth moves of AMP rad at rising
velocity settings, recording peak speed and time to reach the target.

    .venv/bin/python -u edge/panthera/speed_test.py --id 6 [--amp 0.4] [--tmax 0.5] [--vels 0.5,1,2,4]

Only that motor is in the config. Aborts and releases (limp) on fault, leaving the
allowed range (p0 ± amp + 0.25), or exceeding VEL_ABORT.
"""
import os, sys, tempfile, time
import hightorque_robot as h

def arg(name, default, cast=float):
    if name in sys.argv:
        return cast(sys.argv[sys.argv.index(name) + 1])
    return default

MID = arg("--id", 6, int)
AMP = arg("--amp", 0.4)
TMAX = arg("--tmax", 0.5)
VELS = [float(v) for v in arg("--vels", "0.5,1,2,4", str).split(",")]
VEL_ABORT = max(VELS) * 3 + 2

base = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gripper.yaml")).read()
cfg = base.replace("\n              id: 7\n", f"\n              id: {MID}\n").replace("name: gripper", f"name: joint{MID}")
CFG = os.path.join(tempfile.mkdtemp(), "single.yaml"); open(CFG, "w").write(cfg)

robot = h.Robot(CFG)
m = robot.get_motors()[0]
assert m.get_motor_id() == MID

def read():
    robot.send_get_motor_state_cmd(); time.sleep(0.004)
    s = m.get_current_motor_state()
    return float(s.position), float(s.velocity), float(s.torque), int(s.fault)

def release():
    for _ in range(2):
        m.stop(); robot.motor_send_cmd(); time.sleep(0.05)

def move(target, vel, p0, secs=2.5):
    t0 = time.time(); peak_v = 0.0; peak_t = 0.0; t_reach = None; start = read()[0]
    dist = abs(target - start)
    while time.time() - t0 < secs:
        m.pos_vel_MAXtqe(target, vel, TMAX); robot.motor_send_cmd()
        p, v, tq, f = read()
        peak_v = max(peak_v, abs(v)); peak_t = max(peak_t, abs(tq))
        if t_reach is None and abs(p - start) >= 0.9 * dist:
            t_reach = time.time() - t0
        if f or abs(p - p0) > AMP + 0.25 or abs(v) > VEL_ABORT:
            print(f"ABORT pos={p:+.3f} vel={v:+.2f} fault={f}"); release(); os._exit(2)
        if t_reach is not None and time.time() - t0 > t_reach + 0.4:
            break
    return peak_v, peak_t, t_reach, dist

try:
    for _ in range(3): p0 = read()[0]
    if abs(p0) > 50:
        print(f"ABORT: motor {MID} not responding (pos {p0}); check power / CAN channel"); release(); os._exit(3)
    print(f"motor {MID} start {p0:+.4f}  amp {AMP}  tmax {TMAX}")
    print(f"{'vel_set':>7} {'dir':>4} {'peak_v':>7} {'avg_v':>7} {'t90%':>6} {'peak_tq':>7}")
    for vel in VELS:
        for tgt, d in ((p0 + AMP, "out"), (p0, "back")):
            pv, pt, tr, dist = move(tgt, vel, p0)
            avg = (0.9 * dist / tr) if tr else float("nan")
            print(f"{vel:7.2f} {d:>4} {pv:7.2f} {avg:7.2f} {tr if tr else float('nan'):6.2f} {pt:7.2f}", flush=True)
            time.sleep(0.3)
    release()
    print(f"end {read()[0]:+.4f} (released)")
except BaseException as e:
    print("EXC", e); release(); os._exit(1)
os._exit(0)
