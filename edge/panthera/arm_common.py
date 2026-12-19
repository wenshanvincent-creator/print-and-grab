"""Shared helpers for Panthera scripts: config generation + CAN channel auto-detect.

The board shows up as 7 USB serial ports, and the SDK's `serial_id` follows macOS's enumeration
order, which changes between runs (we've seen 7, 2 and 1). So we detect the channel by scanning
and cache it in `.channel`.
"""
import json, os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, ".channel")

# Manual ranges (deg) and the torque caps that were enough to move each joint (2026-12-19 tests).
LIMITS_DEG = {1: (-180, 180), 2: (0, 200), 3: (0, 230), 4: (-90, 90), 5: (-90, 90), 6: (-180, 180)}
TMAX = {1: 1.0, 2: 2.0, 3: 3.0, 4: 2.0, 5: 1.0, 6: 1.0, 7: 0.5}


def motor_block(i, mid):
    return (f"            motor{i}:\n"
            f'              type: "5046_20"\n'
            f"              id: {mid}\n"
            f"              name: joint{mid}\n"
            f"              num: {i}\n"
            "              pos_limit_enable: false\n              pos_upper: 0\n              pos_lower: 0\n"
            "              tor_limit_enable: false\n              tor_upper: 0\n              tor_lower: 0\n")


def make_config(ids, channels):
    """YAML with one CANport per channel in `channels`, each listing motors `ids`."""
    y = ["robot:", "  robot_name: panthera", "  Serial_Type: /dev/ttyACM", "  Seial_baudrate: 4000000",
         "  motor_timeout_ms: 0", "  CANboard_num: 1", "  CANboard:", "    No_1_CANboard:",
         f"      CANport_num: {len(channels)}", "      CANport:"]
    k = 0
    for c in channels:
        y += [f"        CANport_{c}:", f"          serial_id: {c}", f"          motor_num: {len(ids)}", "          motor:"]
        for mid in ids:
            k += 1
            y.append(motor_block(k, mid).rstrip("\n"))
    path = os.path.join(tempfile.mkdtemp(), "panthera.yaml")
    open(path, "w").write("\n".join(y) + "\n")
    return path


_SCAN = r"""
import os, sys, time, hightorque_robot as h
r = h.Robot(sys.argv[1])
for _ in range(5):
    r.send_get_motor_state_cmd(); time.sleep(0.05)
found = {}
for m in r.get_motors():
    p = m.get_current_motor_state().position
    if abs(p) < 50:
        ch = int(m.get_motor_name().split("_")[0][2:])
        found.setdefault(ch, 0); found[ch] += 1
print("FOUND", found, flush=True)
os._exit(0)
"""


def detect_channel(force=False):
    if not force and os.path.exists(CACHE):
        return int(open(CACHE).read().strip())
    path = make_config([1], range(1, 8))
    # rename motors so we can tell channels apart: joint1 on channel c -> "ch{c}_j1"
    txt = open(path).read()
    for c in range(1, 8):
        txt = txt.replace(f"num: {c}\n", f"num: {c}\n", 1)
    lines, out, ch = txt.splitlines(), [], None
    for ln in lines:
        if ln.strip().startswith("serial_id:"):
            ch = int(ln.split(":")[1])
        if ln.strip().startswith("name: joint1") and ch is not None:
            ln = ln.replace("joint1", f"ch{ch}_j1")
        out.append(ln)
    open(path, "w").write("\n".join(out) + "\n")
    res = subprocess.run([sys.executable, "-I", "-c", _SCAN, path], capture_output=True, text=True, timeout=60)
    line = [l for l in res.stdout.splitlines() if l.startswith("FOUND")]
    found = eval(line[0][6:]) if line else {}
    if not found:
        raise RuntimeError("no motors found on any channel (arm power off?)")
    ch = max(found, key=found.get)
    open(CACHE, "w").write(str(ch))
    return ch


def open_robot(ids):
    """Robot with only `ids`, on the detected channel. Re-detects once if motors don't answer."""
    import time
    import hightorque_robot as h
    for attempt in (0, 1):
        ch = detect_channel(force=attempt == 1)
        if attempt == 1:
            print(f"(re-detected channel {ch})", flush=True)
        r = h.Robot(make_config(ids, [ch]))
        ms = {m.get_motor_id(): m for m in r.get_motors()}
        for _ in range(3):
            r.send_get_motor_state_cmd(); time.sleep(0.03)
        if all(abs(ms[i].get_current_motor_state().position) < 50 for i in ids):
            return r, ms
        if attempt == 1:
            raise RuntimeError("motors not responding")
        # can't build a second Robot reliably in one process: let the caller re-run
        open(CACHE, "w").write("")
        os.remove(CACHE)
        print("channel changed: re-run the command", flush=True)
        os._exit(6)
