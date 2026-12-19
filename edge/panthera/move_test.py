"""Small motion test on ONE motor (default: gripper, ID 7).

Moves +DELTA rad from the current position with a low torque cap, holds, returns,
then releases (stop -> limp). Aborts and releases on fault, overshoot, or overspeed.

    .venv/bin/python -u edge/panthera/move_test.py [delta_rad] [--id N] [--hold SECONDS]

Builds a config holding only that motor (from gripper.yaml), so no other joint can be commanded.
"""
import os, sys, time
import hightorque_robot as h

import tempfile
args = sys.argv[1:]
MID = 7
if "--id" in args:
    i = args.index("--id"); MID = int(args[i + 1]); del args[i:i + 2]
HOLD = 2.0
TMAX_ARG = None
if "--tmax" in args:
    i = args.index("--tmax"); TMAX_ARG = float(args[i + 1]); del args[i:i + 2]
if "--hold" in args:
    i = args.index("--hold"); HOLD = float(args[i + 1]); del args[i:i + 2]
DELTA = float(args[0]) if args else 0.1
base = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gripper.yaml")).read()
cfg_text = base.replace("\n              id: 7\n", f"\n              id: {MID}\n").replace("name: gripper", f"name: joint{MID}")
CFG = os.path.join(tempfile.mkdtemp(), "single.yaml")
open(CFG, "w").write(cfg_text)
VEL, TMAX = 0.3, (TMAX_ARG if TMAX_ARG is not None else 0.5)  # rad/s, N·m (torque scaling depends on true motor type)
# Joint ranges from the Panthera-HT manual (degrees). Max joint speed per manual: 57.3 deg/s = 1 rad/s.
import math
LIMITS_DEG = {1: (-180, 180), 2: (0, 200), 3: (0, 230), 4: (-90, 90), 5: (-90, 90), 6: (-180, 180)}
MAX_SPEED = 1.0
ABORT_DEV, ABORT_VEL = 0.35, 1.5

robot = h.Robot(CFG)
motors = robot.get_motors()
assert len(motors) == 1
m = motors[0]
assert m.get_motor_id() == MID, m.get_motor_id()

def state():
    robot.send_get_motor_state_cmd(); time.sleep(0.02)
    return m.get_current_motor_state()

def release():
    m.stop(); robot.motor_send_cmd(); time.sleep(0.05)
    m.stop(); robot.motor_send_cmd()

def safe_return(p0, secs=3.0):
    """Gravity-safe abort: drive back to the start pose slowly, then the caller releases."""
    t0 = time.time()
    while time.time() - t0 < secs:
        m.pos_vel_MAXtqe(p0, 0.2, TMAX); robot.motor_send_cmd(); time.sleep(0.03)

def go(target, secs, p0):
    t0 = time.time()
    best = None; best_t = t0
    while time.time() - t0 < secs:
        m.pos_vel_MAXtqe(target, VEL, TMAX); robot.motor_send_cmd()
        s = state()
        print(f"t={time.time()-t0:4.2f} tgt={target:+.3f} pos={s.position:+.4f} vel={s.velocity:+.3f} tq={s.torque:+.3f} mode={s.mode} fault={s.fault}")
        if s.fault or abs(s.position - p0) > ABORT_DEV or abs(s.velocity) > ABORT_VEL:
            print("ABORT: returning to start before release"); safe_return(p0); release(); os._exit(2)
        # Stall = torque pinned at the cap with no progress toward the target for 1 s -> probably blocked.
        dist = abs(target - s.position)
        if best is None or dist < best - 0.01:
            best, best_t = dist, time.time()
        if dist > 0.05 and abs(s.torque) > 0.9 * TMAX and time.time() - best_t > 1.0:
            print(f"STALL at pos={s.position:+.4f} tq={s.torque:+.3f}: blocked or not enough torque; returning to start")
            safe_return(p0); release(); os._exit(5)
        time.sleep(0.03)
    return s.position  # MotorState is a live reference: copy the value out

try:
    for _ in range(3): s = state()
    p0 = float(s.position)
    if abs(p0) > 50:
        print(f"ABORT: motor {MID} not responding (pos {p0}); check power / CAN channel"); release(); os._exit(3)
    if MID in LIMITS_DEG:
        lo, hi = (math.radians(v) for v in LIMITS_DEG[MID])
        if not (lo - 0.02 <= p0 + DELTA <= hi + 0.02):
            print(f"REFUSED: target {p0 + DELTA:+.3f} rad is outside joint {MID} range [{lo:+.3f}, {hi:+.3f}] (manual)"); release(); os._exit(4)
    print(f"motor {MID} start pos {p0:+.4f}; moving {DELTA:+.3f} rad (vel {VEL}, tmax {TMAX})")
    p1 = go(p0 + DELTA, HOLD, p0)
    p2 = go(p0, 2.0, p0)
    release()
    time.sleep(0.2); s3 = state()
    print(f"RESULT moved {p1 - p0:+.4f} (asked {DELTA:+.3f}); returned err {p2 - p0:+.4f}; after release mode={s3.mode} pos={s3.position:+.4f}")
except BaseException as e:
    print("EXC", e); release(); os._exit(1)
os._exit(0)
