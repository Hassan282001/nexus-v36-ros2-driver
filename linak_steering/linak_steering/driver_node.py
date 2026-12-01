"""ROS 2 node ``wheel_driver``: CAN driver of the Nexus V3 wheel system.

Thin rclpy wrapper: all CAN work is in ``driver/wheel_driver.py`` (no ROS there).

Topics (w = fr, fl, bl, br)
  in   /nexus/<w>_v/command    std_msgs/Float64          wheel speed, rad/s, + = forward
  in   /nexus/<w>_r/command    std_msgs/Float64          steering angle, rad, + = wheel turned left
  in   /nexus/lift/command_mm  std_msgs/Float32          frame height target, mm (all four lift actuators)
  out  /nexus/<w>_v/feedback   std_msgs/Float64          measured wheel speed, rad/s
  out  /nexus/<w>_r/feedback   std_msgs/Float64          measured steering angle, rad
  out  /nexus/lift/feedback_mm std_msgs/Float32MultiArray lift positions fr, fl, bl, br, mm
  out  /wheel_driver/status    std_msgs/String           JSON: state, every device, bus counters (2 Hz)
  out  /wheel_driver/motion_allowed std_msgs/Bool       True only while enabled and not stopped (20 Hz)
Services (std_srvs/Trigger)
  /wheel_driver/enable        drives on, brakes released (PS4 Options)
  /wheel_driver/disable       wheels 0, brakes on, drives off (PS4 Share)
  /wheel_driver/stop_all      everything stops now, until enable (PS4 Circle)
  /wheel_driver/reset_faults  clear faults / restart devices, then enable again
"""

import json
import math
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64, String
from std_srvs.srv import Trigger

from .driver.config import WHEELS, DriverConfig, parse_wheel_list
from .driver.wheel_driver import WheelDriver


class WheelDriverNode(Node):
    """ROS 2 interface of the wheel driver."""

    def __init__(self):
        super().__init__("wheel_driver")
        d = DriverConfig()
        p = {name: self.declare_parameter(name, default).value for name, default in (
            ("can_channel", d.can_channel),
            ("can_interface", d.can_interface),
            ("sevcon_password", d.sevcon_password),
            ("speed_method", d.speed_method),
            ("wheels", "all"),
            ("steering", "all"),
            ("lift_enabled", d.lift_enabled),
            ("lift_min_mm", d.lift_min_mm),
            ("max_wheel_speed_rad_s", d.max_wheel_speed_rad_s),
            ("sevcon_watchdog_ms", d.sevcon_watchdog_ms),
            ("steering_offsets_rad", [d.steering_offsets_rad[w] for w in WHEELS]),
        )}
        offsets = [float(v) for v in p["steering_offsets_rad"]]
        if len(offsets) != 4:
            raise ValueError("steering_offsets_rad needs 4 values: fr, fl, bl, br")
        self.cfg = DriverConfig(
            can_interface=str(p["can_interface"]), can_channel=str(p["can_channel"]),
            sevcon_password=int(p["sevcon_password"]), speed_method=str(p["speed_method"]),
            wheels=parse_wheel_list(p["wheels"]), steering=parse_wheel_list(p["steering"]),
            lift_enabled=bool(p["lift_enabled"]), lift_min_mm=float(p["lift_min_mm"]),
            max_wheel_speed_rad_s=float(p["max_wheel_speed_rad_s"]),
            sevcon_watchdog_ms=int(p["sevcon_watchdog_ms"]),
            steering_offsets_rad=dict(zip(WHEELS, offsets))).validate()
        self.get_logger().info(
            f"CAN {self.cfg.can_channel}: wheel drives {list(self.cfg.wheels) or 'none'}, "
            f"steering {list(self.cfg.steering) or 'none'}, lift {'on' if self.cfg.lift_enabled else 'off'}")
        self.driver = None                    # created last: it opens the CAN bus

        self.speed_pub, self.angle_pub = {}, {}
        for w in WHEELS:
            self.create_subscription(Float64, f"/nexus/{w}_v/command",
                                     lambda m, w=w: self.driver.set_wheel_speed(w, m.data), 10)
            self.create_subscription(Float64, f"/nexus/{w}_r/command",
                                     lambda m, w=w: self.driver.set_steering_angle(w, m.data), 10)
            self.speed_pub[w] = self.create_publisher(Float64, f"/nexus/{w}_v/feedback", 10)
            self.angle_pub[w] = self.create_publisher(Float64, f"/nexus/{w}_r/feedback", 10)
        self.create_subscription(Float32, "/nexus/lift/command_mm", lambda m: self.driver.set_lift_mm(m.data), 10)
        self.lift_pub = self.create_publisher(Float32MultiArray, "/nexus/lift/feedback_mm", 10)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.motion_pub = self.create_publisher(Bool, "~/motion_allowed", 10)

        for name in ("enable", "disable", "stop_all", "reset_faults"):
            self.create_service(Trigger, f"~/{name}", lambda _req, res, n=name: self._reply(
                res, getattr(self.driver, "request_" + n)()))
        self.create_timer(0.05, self._publish_feedback)      # 20 Hz
        self.create_timer(0.5, self._publish_status)         # 2 Hz
        self.driver = WheelDriver(self.cfg, self._log)       # opens can0 (python-can, as V1)
        self.driver.start()

    def _log(self, level, text):
        # One call line per level: rclpy refuses a different level from the same line of code
        # ("Logger severity cannot be changed between calls").
        try:                                   # never let logging break the driver (e.g. during shutdown)
            logger = self.get_logger()
            if level == "error":
                logger.error(text)
            elif level == "warning":
                logger.warning(text)
            else:
                logger.info(text)
        except Exception:  # noqa: BLE001
            print(f"[wheel_driver] {level}: {text}")

    @staticmethod
    def _reply(response, result):
        response.success, response.message = bool(result[0]), str(result[1])
        return response

    def _publish_feedback(self):
        self.motion_pub.publish(Bool(data=self.driver.motion_allowed()))
        snap = self.driver.snapshot()
        for w in WHEELS:
            fb = snap["wheels"][w]
            if fb["speed_rad_s"] is not None:
                self.speed_pub[w].publish(Float64(data=float(fb["speed_rad_s"])))
            if fb["angle_rad"] is not None:
                self.angle_pub[w].publish(Float64(data=float(fb["angle_rad"])))
        if snap["lift_mm"]:
            self.lift_pub.publish(Float32MultiArray(
                data=[math.nan if v is None else float(v) for v in snap["lift_mm"]]))

    def _publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self.driver.snapshot(), default=str)))


def _stop_on_sigterm(_signum, _frame):
    """SIGTERM (``kill``, launch after its SIGINT timeout) ends the node like Ctrl-C does."""
    raise KeyboardInterrupt


def main(args=None):
    """``ros2 run linak_steering wheel_driver``"""
    # Ctrl-C / SIGTERM arrive as KeyboardInterrupt (rclpy's own handler would shut ROS down first),
    # so the switch-off below still runs with working logging.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_on_sigterm)
    node, code = None, 0
    try:
        try:
            node = WheelDriverNode()
        except Exception as exc:  # noqa: BLE001 - e.g. bad setting, can0 missing: say it clearly
            print(f"wheel_driver could not start: {exc}\n(settings: config/wheel_system.yaml)")
            code = 1                          # exit code 1: the launch file then stops the other nodes
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001 - unexpected error while running: still switch off below
        print(f"wheel_driver stopped by an error: {exc!r}")
        code = 1
    finally:
        # a 2nd Ctrl-C, or launch's SIGTERM, must not cut the switch-off short (launch SIGKILLs after
        # sigterm_timeout + sigkill_timeout if it really hangs)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        if node is not None:
            if node.driver is not None:
                node.driver.shutdown()        # wheels 0, brakes on, drives off
            node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    main()
