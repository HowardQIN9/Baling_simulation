#!/usr/bin/env python3
"""Combined driving / loader teleoperation using Gazebo Transport at 20 Hz."""
import argparse
import os
import select
import sys
import termios
import time
import tty

from gz.msgs10.double_pb2 import Double
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node
from teleop_controls import Controls


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spear', action='store_true',
                        help='Control the spear attachment (no grip controller required)')
    args = parser.parse_args()
    if not sys.stdin.isatty():
        raise SystemExit("Run this controller in an interactive terminal.")
    if args.spear:
        os.environ.setdefault("GZ_PARTITION", "spear_manual")
    node = Node()
    drive = node.advertise("/model/simple_tractor/cmd_vel", Twist)
    lift = node.advertise("/tractor/loader/lift/valve", Double)
    tilt = node.advertise("/tractor/loader/tilt/valve", Double)

    grip = node.advertise("/tractor/loader/grip/valve", Double)

    required = [("drive", drive), ("lift", lift), ("tilt", tilt)]
    if not args.spear:
        required.append(("grip", grip))
    print("Waiting for Gazebo's " + ", ".join(name for name, _ in required) + " controllers...", flush=True)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if all(pub.has_connections() for _, pub in required):
            break
        time.sleep(0.1)
    else:
        missing = [name for name, pub in required
                   if not pub.has_connections()]
        raise SystemExit(
            "No Gazebo subscriber for: " + ", ".join(missing) + ".\n"
            "The hydraulic plugin is missing, or the terminals use different GZ_PARTITION settings.\n"
            "Close the old Gazebo simulation and restart from the project directory:\n" +
            ("  bash scripts/run_spear.sh\n" if args.spear else "  bash scripts/run_sim.sh\n") +
            "Then run this controller again.")

    def publish(speed, yaw, lift_value, tilt_value, grip_value):
        msg = Twist()
        msg.linear.x, msg.angular.z = speed, yaw
        drive.publish(msg)
        lift.publish(Double(data=lift_value))
        tilt.publish(Double(data=tilt_value))
        if not args.spear:
            grip.publish(Double(data=grip_value))

    print("Attachment: " + ("SPEAR" if args.spear else "GRIP"))
    print("""Tractor + loader control (keep this terminal focused)
W/S: increase/decrease speed target   A/D: adjust steering target   C: straighten
U/J: increase/decrease lift valve   I/K: increase/decrease tilt valve
O: open grip   P: close grip (grip attachment only)
N: neutral all loader valves, hold position / clamp force
SPACE: stop driving and neutral loader   Q or Ctrl-C: stop and exit

Commands latch: releasing a key does not stop motion. Use N or SPACE.
Loader valve targets change by 0.10 per press; range -1 to +1.
Speed, steering angle, and valve commands ramp gradually toward their targets.
Positive lift raises the boom; positive tilt rolls the attachment carrier back.
Do not run another driving teleop at the same time.
""")
    old_settings = termios.tcgetattr(sys.stdin)
    controls = Controls()
    previous = time.monotonic()
    try:
        # cbreak retains normal Ctrl-C / signal behavior while reading single keys.
        tty.setcbreak(sys.stdin.fileno())
        while True:
            started = time.monotonic()
            quit_requested = False
            if select.select([sys.stdin], [], [], 0)[0]:
                # Drain available input so key-repeat cannot leave Space/Q
                # queued behind stale commands in Python's text buffer.
                for key in os.read(sys.stdin.fileno(), 64).decode(errors='ignore').lower():
                    if key == "q":
                        quit_requested = True
                        break
                    controls.key(key, args.spear)
            if quit_requested:
                break
            speed, yaw, lift_value, tilt_value, grip_value = controls.step(started-previous)
            previous = started
            publish(speed, yaw, lift_value, tilt_value, grip_value)
            print(f"\rspeed={speed:+.1f} yaw={yaw:+.1f} "
                  f"steer={controls.value['steering']:+.2f} "
                  f"lift={lift_value:+.2f} tilt={tilt_value:+.2f} "
                  + ("" if args.spear else f"grip={grip_value:+.1f} ") +
                  f"hydraulics={'CONNECTED' if all(p.has_connections() for _, p in required) else 'DISCONNECTED'}  ",
                  end="", flush=True)
            time.sleep(max(0, 0.05 - (time.monotonic() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        for _ in range(3):
            publish(0, 0, 0, 0, 0)
            time.sleep(0.05)
        print("\nStopped. Loader valves neutral.")


if __name__ == "__main__":
    main()
