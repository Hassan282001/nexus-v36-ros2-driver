"""Start the wheel system: wheel_driver + vehicle_control.

    ros2 launch linak_steering wheel_system.launch.py

Optional arguments:
  config:=/path/file.yaml   parameter file (default: the installed config/wheel_system.yaml)
  can_channel:=can0         CAN interface (default: from the config)
  wheels:=all               wheel drives to use: all | none | e.g. fr  or  fr,bl
  steering:=all             steering actuators to use: all | none | e.g. fr
  lift:=true                the four frame-height actuators: true | false
  vehicle_control:=true     false = driver only (to test single wheels with ros2 topic pub)

Example, one wheel only (wheels off the ground!):
    ros2 launch linak_steering wheel_system.launch.py wheels:=fr steering:=fr lift:=false vehicle_control:=false
"""

import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    config = arg("config")
    # Launch arguments override the config file. They go into a second parameter file under "wheel_driver:",
    # given AFTER the config: a node-specific value beats a "for all nodes" one, and of two node-specific values
    # the later file wins. (A "parameters=[{...}]" dict is "for all nodes", and launch puts -p arguments BEFORE
    # the config file, so both were silently overridden by the config: found on the robot, 2026-10-13.)
    overrides = {key: arg(name) for key, name in (("can_channel", "can_channel"), ("wheels", "wheels"),
                                                  ("steering", "steering")) if arg(name)}
    if arg("lift"):
        overrides["lift_enabled"] = arg("lift").lower() in ("true", "1", "yes")
    params = [config]
    if overrides:
        with tempfile.NamedTemporaryFile("w", prefix="wheel_driver_args_", suffix=".yaml", delete=False) as f:
            yaml.safe_dump({"wheel_driver": {"ros__parameters": overrides}}, f)
        params.append(f.name)
    # sigterm_timeout: give the driver time to stop the wheels, apply the brakes and switch the
    # drives off after Ctrl-C before launch escalates to SIGTERM / SIGKILL.
    # on_exit: if the driver stops (could not start, e.g. can0 missing, or crashed), everything stops.
    nodes = [Node(package="linak_steering", executable="wheel_driver", name="wheel_driver",
                  output="screen", emulate_tty=True, parameters=params,
                  sigterm_timeout="30", sigkill_timeout="10",
                  on_exit=Shutdown(reason="wheel_driver stopped"))]
    if arg("vehicle_control").lower() in ("true", "1", "yes"):
        nodes.append(Node(package="linak_steering", executable="vehicle_control", name="vehicle_control",
                          output="screen", emulate_tty=True, parameters=[config]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution(
            [FindPackageShare("linak_steering"), "config", "wheel_system.yaml"])),
        DeclareLaunchArgument("can_channel", default_value=""),
        DeclareLaunchArgument("wheels", default_value=""),
        DeclareLaunchArgument("steering", default_value=""),
        DeclareLaunchArgument("lift", default_value=""),
        DeclareLaunchArgument("vehicle_control", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
