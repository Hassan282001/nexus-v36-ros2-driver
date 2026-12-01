"""Start everything needed to drive the robot with a PS4 controller:
joy_node (controller input) + ps4_teleop + the wheel system (wheel_driver + vehicle_control).

    ros2 launch ps4_teleop ps4_teleop.launch.py

Optional arguments:
  with_driver:=false     only the controller part (the wheel system already runs elsewhere)
  input_source:=device   no joy package installed: read /dev/input/js0 directly
  can_channel:=can0      passed to the wheel system (default: from its config)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _actions(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    config = PathJoinSubstitution([FindPackageShare("ps4_teleop"), "config", "ps4_teleop.yaml"])
    actions = []
    if arg("input_source") != "device":
        # SDL_JOYSTICK_HIDAPI=0 makes joy_node use the Linux driver, so the button/axis numbers are
        # the kernel's (the ones in ps4_teleop.yaml) and not SDL's own PS4 layout.
        actions.append(Node(package="joy", executable="joy_node", name="joy_node", output="screen",
                            parameters=[config], additional_env={"SDL_JOYSTICK_HIDAPI": "0"}))
    # on_exit: without the teleop there is no STOP button, so everything stops (the driver switches off)
    actions.append(Node(package="ps4_teleop", executable="ps4_teleop", name="ps4_teleop", output="screen",
                        emulate_tty=True, parameters=[config, {"input_source": arg("input_source") or "joy"}],
                        on_exit=Shutdown(reason="ps4_teleop stopped")))
    if arg("with_driver").lower() in ("true", "1", "yes"):
        driver_args = {"can_channel": arg("can_channel")} if arg("can_channel") else {}
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("linak_steering"), "launch", "wheel_system.launch.py"])),
            launch_arguments=driver_args.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("with_driver", default_value="true"),
        DeclareLaunchArgument("input_source", default_value="joy"),
        DeclareLaunchArgument("can_channel", default_value=""),
        OpaqueFunction(function=_actions),
    ])
