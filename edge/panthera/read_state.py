"""Read-only check of the Panthera arm: connects, prints motor versions and joint states.

Sends NO motion commands. Joints stay limp (mode 0), so you can move them by hand
and watch positions change with --watch.

    uv venv -p 3.10 .venv && uv pip install -p .venv/bin/python <path-to>/hightorque_robot-1.0.0-cp310-cp310-macosx_12_0_arm64.whl
    .venv/bin/python -u edge/panthera/read_state.py [--watch]
"""
import os
import sys
import time

import hightorque_robot as h

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm.yaml")


def main() -> None:
    robot = h.Robot(CFG)  # SDK prints its own bring-up log (board + motor versions)
    motors = robot.get_motors()
    try:
        while True:
            robot.send_get_motor_state_cmd()
            time.sleep(0.05)
            row = []
            for m in motors:
                s = m.get_current_motor_state()
                row.append(f"{m.get_motor_name()}:{s.position:+.3f}" + (f"!F{s.fault}" if s.fault else ""))
            print("  ".join(row), flush=True)
            if "--watch" not in sys.argv:
                break
            time.sleep(0.15)
    except KeyboardInterrupt:
        pass
    # The SDK's background threads keep the interpreter alive; exit hard.
    os._exit(0)


if __name__ == "__main__":
    main()
