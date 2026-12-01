"""ROS 2 node ``ps4_teleop``: drive the Nexus V3 robot with a PS4 controller.

No CAN or hardware code here: it publishes drive commands and calls services.
All decisions are in ``teleop_logic.py`` (the controls are listed there and in docs/01_driver_overview.md section 10).

Input (parameter ``input_source``)
  joy      /joy (sensor_msgs/Joy) from joy_node, package ros-lyrical-joy (default)
  device   reads /dev/input/js0 itself (only if the joy package is not installed)
Topics
  out  /nexus/cmd_vel              geometry_msgs/Twist   to vehicle_control, 20 Hz while driving
  out  /nexus/lift/command_mm      std_msgs/Float32      lift target while the d-pad is held
  in   /vehicle_control/mode       std_msgs/String       current drive mode
  in   /nexus/lift/feedback_mm     std_msgs/Float32MultiArray   lift positions
Services called (std_srvs/Trigger)
  /wheel_driver/enable, /wheel_driver/disable, /wheel_driver/stop_all,
  /vehicle_control/set_mode_car, /set_mode_four_wheel, /set_mode_on_the_spot
"""

import math
import signal
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, Float32MultiArray, String
from std_srvs.srv import Trigger

from .js_reader import JsReader
from .teleop_logic import TeleopConfig, TeleopLogic

SERVICES = {
    "enable": "/wheel_driver/enable",
    "disable": "/wheel_driver/disable",
    "stop_all": "/wheel_driver/stop_all",
    "car": "/vehicle_control/set_mode_car",
    "four_wheel": "/vehicle_control/set_mode_four_wheel",
    "on_the_spot": "/vehicle_control/set_mode_on_the_spot",
}


class Ps4TeleopNode(Node):
    """ROS 2 wrapper of TeleopLogic."""

    def __init__(self):
        super().__init__("ps4_teleop")
        source = self.declare_parameter("input_source", "joy").value
        device = self.declare_parameter("device_path", "/dev/input/js0").value
        # every TeleopConfig field is a parameter with the same name (see config/ps4_teleop.yaml)
        cfg = TeleopConfig(**{f.name: type(f.default)(self.declare_parameter(f.name, f.default).value)
                              for f in fields(TeleopConfig)})
        self.logic = TeleopLogic(cfg)
        self.cmd_pub = self.create_publisher(Twist, "/nexus/cmd_vel", 10)
        self.lift_pub = self.create_publisher(Float32, "/nexus/lift/command_mm", 10)
        self.create_subscription(String, "/vehicle_control/mode",
                                 lambda m: self.logic.set_vehicle_mode(m.data), 10)
        self.create_subscription(Float32MultiArray, "/nexus/lift/feedback_mm", self._on_lift, 10)
        self.reader = None
        if source == "device":
            self.reader = JsReader(device, self._log)
            self.reader.start()
        else:
            self.create_subscription(Joy, "/joy",
                                     lambda m: self.logic.update_input(m.axes, m.buttons, self._now()), 10)
        self.clients_ = {name: self.create_client(Trigger, srv) for name, srv in SERVICES.items()}
        self.create_timer(0.05, self._step)
        self.get_logger().info(
            f"PS4 teleop ({'device ' + device if self.reader else '/joy'}): Options = enable, R2 = drive, "
            "L2 = brake/reverse, stick = steer, R1/L1 = speed limit, Triangle/Square/Cross = car/four-wheel/"
            "on-the-spot, d-pad = lift, Share = disable, Circle = STOP")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, level, text):
        # One call line per level: rclpy refuses a different level from the same line of code
        # ("Logger severity cannot be changed between calls"), so no dict/lookup trick here.
        logger = self.get_logger()
        if level == "error":
            logger.error(text)
        elif level == "warning":
            logger.warning(text)
        else:
            logger.info(text)

    def _on_lift(self, msg):
        values = [v for v in msg.data if math.isfinite(v)]
        if values:
            self.logic.set_lift_feedback(sum(values) / len(values), self._now())

    def _step(self):
        now = self._now()
        if self.reader is not None:
            connected, axes, buttons = self.reader.snapshot()
            if not connected:
                self.logic.mark_disconnected()
            elif axes != self.logic.axes or buttons != self.logic.buttons or not self.logic.connected:
                self.logic.update_input(axes, buttons, now)
            else:
                self.logic.mark_alive(now)
        out = self.logic.step(now)
        for level, text in out.events:
            self._log(level, text)
        if out.twist is not None:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(out.twist[0]), float(out.twist[1])
            self.cmd_pub.publish(msg)
        if out.lift_mm is not None:
            self.lift_pub.publish(Float32(data=float(out.lift_mm)))
        for name in out.requests:
            self._call(name)

    def _call(self, name):
        client = self.clients_[name]
        if not client.service_is_ready():
            self.get_logger().error(f"{client.srv_name} is not available (is the wheel system running?)")
            return
        client.call_async(Trigger.Request()).add_done_callback(
            lambda f, srv=client.srv_name: self._on_reply(srv, f))

    def _on_reply(self, srv, future):
        result = None if future.cancelled() or future.exception() else future.result()
        if result is None:
            self._log("error", f"{srv}: no reply")
        else:
            self._log("info" if result.success else "error", f"{srv}: {result.message}")


def _stop_on_sigterm(_signum, _frame):
    """SIGTERM (``kill``, launch after its SIGINT timeout) ends the node like Ctrl-C does."""
    raise KeyboardInterrupt


def main(args=None):
    """``ros2 run ps4_teleop ps4_teleop``"""
    # Ctrl-C / SIGTERM arrive as KeyboardInterrupt, so a last "speed 0" can still be sent on exit.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_on_sigterm)
    node = None
    try:
        try:
            node = Ps4TeleopNode()
        except Exception as exc:  # noqa: BLE001 - bad setting (wrong value or type): say it clearly
            print(f"ps4_teleop could not start: {exc}\n(check config/ps4_teleop.yaml: whole numbers for "
                  "button/axis numbers, decimals like 0.5 for the others)")
            return 1                          # exit code 1: launch reports it
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.reader is not None:
                node.reader.stop()
            try:
                node.cmd_pub.publish(Twist())          # speed 0 (vehicle_control would stop after 1 s anyway)
            except Exception:  # noqa: BLE001 - ROS may already be shutting down
                pass
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
