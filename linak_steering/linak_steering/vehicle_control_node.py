"""ROS 2 node ``vehicle_control``: one drive command for the robot -> 4 wheel speeds
+ 4 steering angles for the wheel_driver, plus wheel odometry.

Thin rclpy wrapper: the logic is in ``vehicle/controller.py`` (no ROS there). It
talks to the driver only through the per-wheel topics.

Topics (w = fr, fl, bl, br)
  in   /nexus/cmd_vel            geometry_msgs/Twist  linear.x m/s (+ forward), angular.z rad/s (+ = left)
  in   /nexus/<w>_v/feedback, /nexus/<w>_r/feedback   (from the driver)
  in   /wheel_driver/motion_allowed  std_msgs/Bool  False: outputs held at speed 0 (drives off / STOP / fault)
  out  /nexus/<w>_v/command      std_msgs/Float64     wheel speed rad/s, 20 Hz
  out  /nexus/<w>_r/command      std_msgs/Float64     steering angle rad, 20 Hz
  out  /nexus/odom               nav_msgs/Odometry    frame odom -> base_footprint
  out  /vehicle_control/mode     std_msgs/String      requested drive mode (2 Hz, read by the PS4 teleop)
  out  /vehicle_control/status   std_msgs/String      JSON: mode, transition, command, outputs, pose
Services (std_srvs/Trigger)
  /vehicle_control/set_mode_car, /set_mode_four_wheel, /set_mode_on_the_spot   (PS4 Triangle / Square / Cross)
"""

import json
import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from .driver.config import WHEELS
from .vehicle import kinematics as kin
from .vehicle.controller import VehicleController, VehicleParams


class VehicleControlNode(Node):
    """ROS 2 interface of the vehicle controller."""

    def __init__(self):
        super().__init__("vehicle_control")
        d, g = VehicleParams(), kin.Geometry()
        p = {name: self.declare_parameter(name, default).value for name, default in (
            ("wheel_radius", g.wheel_radius),
            ("wheel_increments", g.wheel_increments),
            ("default_mode", d.default_mode),
            ("max_linear_speed", d.max_linear_speed),
            ("max_linear_accel", d.max_linear_accel),
            ("max_yaw_rate", d.max_yaw_rate),
            ("max_yaw_accel", d.max_yaw_accel),
            ("max_steering_rate", d.max_steering_rate),
            ("max_wheel_speed_rad_s", d.max_wheel_speed_rad_s),
            ("steering_offsets_rad", [d.steering_offsets_rad[w] for w in WHEELS]),
        )}
        if len(p["steering_offsets_rad"]) != 4:
            raise ValueError("steering_offsets_rad needs 4 values: fr, fl, bl, br")
        params = VehicleParams(
            geometry=kin.Geometry(wheel_radius=float(p["wheel_radius"]), wheel_increments=int(p["wheel_increments"])),
            default_mode=str(p["default_mode"]),
            max_linear_speed=float(p["max_linear_speed"]), max_linear_accel=float(p["max_linear_accel"]),
            max_yaw_rate=float(p["max_yaw_rate"]), max_yaw_accel=float(p["max_yaw_accel"]),
            max_steering_rate=float(p["max_steering_rate"]),
            max_wheel_speed_rad_s=float(p["max_wheel_speed_rad_s"]),
            steering_offsets_rad=dict(zip(WHEELS, [float(v) for v in p["steering_offsets_rad"]])))
        if min(params.max_linear_speed, params.max_linear_accel, params.max_yaw_rate,
               params.max_yaw_accel, params.max_steering_rate, params.max_wheel_speed_rad_s,
               params.geometry.wheel_radius) <= 0:
            raise ValueError("limits and wheel_radius must be positive")
        self.ctrl = VehicleController(params, self._log)
        geo = params.geometry
        self.get_logger().info(
            f"track {2 * geo.oy:.3f} m, wheelbase {2 * geo.ox:.3f} m, wheel radius {geo.wheel_radius} m, "
            f"limits {params.max_linear_speed} m/s / {params.max_yaw_rate} rad/s, mode {params.default_mode}")

        self.create_subscription(Twist, "/nexus/cmd_vel",
                                 lambda m: self.ctrl.set_twist(m.linear.x, m.angular.z, self._now()), 10)
        self.create_subscription(Bool, "/wheel_driver/motion_allowed",
                                 lambda m: self.ctrl.set_motion_allowed(m.data), 10)
        self.speed_pub, self.angle_pub = {}, {}
        for w in WHEELS:
            self.speed_pub[w] = self.create_publisher(Float64, f"/nexus/{w}_v/command", 10)
            self.angle_pub[w] = self.create_publisher(Float64, f"/nexus/{w}_r/command", 10)
            self.create_subscription(Float64, f"/nexus/{w}_v/feedback",
                                     lambda m, w=w: self.ctrl.set_wheel_feedback(w, self._now(), speed_rad_s=m.data), 10)
            self.create_subscription(Float64, f"/nexus/{w}_r/feedback",
                                     lambda m, w=w: self.ctrl.set_wheel_feedback(w, self._now(), angle_rad=m.data), 10)
        self.odom_pub = self.create_publisher(Odometry, "/nexus/odom", 10)
        self.mode_pub = self.create_publisher(String, "~/mode", 10)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        for mode in kin.MODES:
            self.create_service(Trigger, f"~/set_mode_{mode}", lambda _req, res, m=mode: self._set_mode(res, m))
        self.create_timer(0.05, self._step)          # 20 Hz, as the old base controller
        self.create_timer(0.5, self._publish_status)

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

    def _set_mode(self, res, mode):
        res.success, res.message = self.ctrl.request_mode(mode)
        self.mode_pub.publish(String(data=self.ctrl.requested_mode))
        return res

    def _step(self):
        now = self._now()
        for w, (angle, speed) in self.ctrl.step(now).items():
            self.angle_pub[w].publish(Float64(data=float(angle)))
            self.speed_pub[w].publish(Float64(data=float(speed)))
        odom = self.ctrl.update_odometry(now)
        if odom is not None:
            x, y, th, vx, vy, wz = odom
            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id, msg.child_frame_id = "odom", "base_footprint"
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = vx, vy, wz
            self.odom_pub.publish(msg)

    def publish_zero(self):
        """Speed 0 to every wheel (on exit). Never raises."""
        try:
            for w in WHEELS:
                self.speed_pub[w].publish(Float64(data=0.0))
        except Exception:  # noqa: BLE001 - ROS may already be shutting down
            pass

    def _publish_status(self):
        self.mode_pub.publish(String(data=self.ctrl.requested_mode))
        self.status_pub.publish(String(data=json.dumps(self.ctrl.status(self._now()))))


def _stop_on_sigterm(_signum, _frame):
    """SIGTERM (``kill``, launch after its SIGINT timeout) ends the node like Ctrl-C does."""
    raise KeyboardInterrupt


def main(args=None):
    """``ros2 run linak_steering vehicle_control``"""
    # Ctrl-C / SIGTERM arrive as KeyboardInterrupt (not as an rclpy shutdown), so the node can
    # still publish speed 0 to every wheel before it exits (the driver would also stop after 0.5 s).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_on_sigterm)
    node = None
    try:
        try:
            node = VehicleControlNode()
        except Exception as exc:  # noqa: BLE001 - bad setting (wrong value or type): say it clearly
            print(f"vehicle_control could not start: {exc}\n(check config/wheel_system.yaml: whole numbers "
                  "without a decimal point for wheel_increments, decimals like 0.5 for the others)")
            return 1                          # exit code 1: launch reports it
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.publish_zero()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
