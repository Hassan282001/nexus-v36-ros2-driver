"""Checks the running wheel system through real ROS 2 (started by run_ros2_test.sh).

Pretends to be joy_node with a DualShock 4 (publishes /joy), uses the real services and topics,
and prints one PASS/FAIL line per check. Talks only to ROS; the CAN side is the simulator.
"""

import json
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32MultiArray, String

# DualShock 4 numbers with SDL_JOYSTICK_HIDAPI=0 (as config/ps4_teleop.yaml)
CROSS, CIRCLE, TRIANGLE, SQUARE, L1, R1, SHARE, OPTIONS = 0, 1, 2, 3, 4, 5, 8, 9
STICK_X, L2, R2, DPAD_Y = 0, 2, 5, 7

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"   ({detail})" if detail else ""), flush=True)


class Tester(Node):
    def __init__(self):
        super().__init__("nexus_ros2_check")
        self.joy_pub = self.create_publisher(Joy, "/joy", 10)
        self.twists, self.allowed, self.status, self.vstatus = [], None, {}, {}
        self.odom, self.lift = None, None
        self.create_subscription(Twist, "/nexus/cmd_vel", lambda m: self.twists.append((m.linear.x, m.angular.z)), 10)
        self.create_subscription(Bool, "/wheel_driver/motion_allowed", lambda m: setattr(self, "allowed", m.data), 10)
        self.create_subscription(String, "/wheel_driver/status", lambda m: setattr(self, "status", json.loads(m.data)), 10)
        self.create_subscription(String, "/vehicle_control/status", lambda m: setattr(self, "vstatus", json.loads(m.data)), 10)
        self.create_subscription(Odometry, "/nexus/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Float32MultiArray, "/nexus/lift/feedback_mm", lambda m: setattr(self, "lift", list(m.data)), 10)
        self.axes = [0.0] * 8
        self.axes[L2] = self.axes[R2] = 1.0                    # triggers released
        self.buttons = [0] * 13

    def run(self, seconds, **change):
        """Publish the controller state at 20 Hz for ``seconds`` (a0=..., b9=... change it first)."""
        for key, value in change.items():
            if key[0] == "a":
                self.axes[int(key[1:])] = value
            else:
                self.buttons[int(key[1:])] = value
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = Joy()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.axes, msg.buttons = list(self.axes), list(self.buttons)
            self.joy_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def press(self, button):
        self.run(0.2, **{f"b{button}": 1})
        self.run(0.4, **{f"b{button}": 0})

    def wait(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.run(0.1)
            if cond():
                return True
        return cond()

    def rpm(self):
        return [d.get("target_rpm") for d in self.status.get("devices", []) if d["device"].startswith("sevcon")]

    def brakes(self):
        return [d.get("brake_released") for d in self.status.get("devices", []) if d["device"].startswith("sevcon")]


def main():
    rclpy.init()
    t = Tester()
    names = {n for n, _ns in t.get_node_names_and_namespaces()}
    t.wait(lambda: {"wheel_driver", "vehicle_control", "ps4_teleop"} <= {n for n, _ in t.get_node_names_and_namespaces()}, 20)
    names = {n for n, _ns in t.get_node_names_and_namespaces()}
    check("nodes running: wheel_driver, vehicle_control, ps4_teleop, joy_node",
          {"wheel_driver", "vehicle_control", "ps4_teleop", "joy_node"} <= names, ", ".join(sorted(names)))
    wanted = {"/wheel_driver/enable", "/wheel_driver/disable", "/wheel_driver/stop_all", "/wheel_driver/reset_faults",
              "/vehicle_control/set_mode_car", "/vehicle_control/set_mode_four_wheel",
              "/vehicle_control/set_mode_on_the_spot"}
    t.wait(lambda: wanted <= {n for n, _t in t.get_service_names_and_types()}, 20)   # discovery takes a moment
    services = {n for n, _t in t.get_service_names_and_types()}
    check("all 7 services offered", wanted <= services, ", ".join(sorted(wanted - services)) or "")
    ok = t.wait(lambda: t.status.get("state") == "READY" and not t.status.get("busy"), 40)
    check("driver started: READY, drives off, brakes on", ok and t.allowed is False and not any(t.brakes()),
          f"state {t.status.get('state')}, last_error '{t.status.get('last_error', '')}'")

    t.run(1.0)
    t.run(2.0, a5=-1.0)                                   # R2 before enable: nothing may move
    check("R2 before Options: no motion", t.allowed is False and all(r == 0 for r in t.rpm()), f"rpm {t.rpm()}")
    t.run(0.5, a5=1.0)

    t.press(OPTIONS)
    ok = t.wait(lambda: t.allowed is True, 15)
    check("Options: enabled, motion allowed, brakes released", ok and all(t.brakes()), f"brakes {t.brakes()}")

    t.press(R1)
    t.press(R1)                                           # speed limit 0.1 -> 0.2 m/s
    t.run(5.0, a5=-1.0, a0=0.5)                           # R2 full, stick half left
    vx, w = t.twists[-1] if t.twists else (0, 0)
    rpm = t.rpm()
    check("R2 + stick left: teleop sends 0.2 m/s with a left turn", abs(vx - 0.2) < 1e-3 and w > 0, f"twist {vx:.3f}, {w:.4f}")
    check("wheels turn: right side faster, signs as the old code (fr/br negative)",
          len(rpm) == 4 and rpm[0] < 0 < rpm[1] and rpm[2] > 0 > rpm[3] and abs(rpm[0]) > rpm[1], f"rpm {rpm}")
    pose = t.odom.pose.pose.position if t.odom else None
    check("odometry moves forward and to the left", pose is not None and pose.x > 0.3 and pose.y > 0,
          f"x {pose.x:.2f} y {pose.y:.2f}" if pose else "no /nexus/odom")
    t.run(0.1, a0=0.0, a5=1.0)                            # release R2
    ok = t.wait(lambda: all(r == 0 for r in t.rpm()), 6)
    check("R2 released: robot slows down to 0", ok, f"rpm {t.rpm()}")

    t.press(SQUARE)
    ok = t.wait(lambda: t.vstatus.get("mode") == "four_wheel" and t.vstatus.get("transition") == "NONE", 15)
    check("Square: four-wheel mode", ok, f"{t.vstatus.get('mode')} / {t.vstatus.get('transition')}")
    t.press(CROSS)
    ok = t.wait(lambda: t.vstatus.get("mode") == "on_the_spot" and t.vstatus.get("transition") == "NONE", 15)
    angles = t.vstatus.get("angles_rad", {})
    check("Cross: on-the-spot mode, wheels at about +-52 deg", ok and all(0.85 < abs(a) < 0.97 for a in angles.values()),
          f"angles {angles}")
    t.run(3.0, a5=-1.0, a0=1.0)                           # spin left
    w = t.twists[-1][1] if t.twists else 0
    check("on the spot: R2 + stick left spins left", w > 0 and any(r != 0 for r in t.rpm()), f"w {w:.3f}, rpm {t.rpm()}")
    t.run(0.1, a0=0.0, a5=1.0)
    t.wait(lambda: all(r == 0 for r in t.rpm()), 6)
    t.press(TRIANGLE)
    ok = t.wait(lambda: t.vstatus.get("mode") == "car" and t.vstatus.get("transition") == "NONE", 15)
    check("Triangle: back to car mode", ok)

    start = (sum(t.lift) / len(t.lift)) if t.lift else None
    t.run(3.0, a7=1.0)                                    # d-pad up held
    t.run(1.0, a7=0.0)
    end = (sum(t.lift) / len(t.lift)) if t.lift else None
    check("d-pad up: lift goes up, stops on release", start is not None and end is not None and end > start + 5,
          f"{start} -> {end} mm" if start is not None and end is not None else "no lift feedback")

    t.run(1.0, a5=-1.0)
    t.press(CIRCLE)
    ok = t.wait(lambda: t.allowed is False and t.status.get("state") == "READY" and not t.status.get("busy"), 15)
    check("Circle STOP: speed 0, drives off, brakes on", ok and not any(t.brakes()) and t.status.get("stop_latched"),
          f"state {t.status.get('state')}, brakes {t.brakes()}")
    t.run(1.0, a5=1.0)
    t.press(OPTIONS)
    check("Options again: enabled", t.wait(lambda: t.allowed is True, 15))
    t.press(SHARE)
    ok = t.wait(lambda: t.allowed is False and t.status.get("state") == "READY" and not t.status.get("busy"), 15)
    check("Share: disabled, brakes on", ok and not any(t.brakes()))
    t.destroy_node()
    rclpy.shutdown()
    failed = RESULTS.count(False)
    print(f"ROS2_CHECKS: {len(RESULTS) - failed} passed, {failed} failed", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
