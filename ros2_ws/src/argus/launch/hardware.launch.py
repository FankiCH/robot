"""Run the same Argus mission against ROS drivers on a physical robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from argus import bringup


def setup(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    installed = bringup.share()
    args = bringup.core_actions(False, value("profile"), value("output"),
                                auto_start=value("autostart") == "true", model=value("mic_model"))
    if value("urdf"):
        args.append(bringup.robot_description(value("urdf"), False))
    if value("navigation") == "true":
        args += bringup.navigation(False, value("nav_params"), value("map"), value("slam") == "true")
    if value("rviz") == "true":
        args.append(bringup.rviz(False))
    return args


def generate_launch_description():
    config = bringup.share() / "config"
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value=str(config / "hardware.yaml")),
        DeclareLaunchArgument("nav_params", default_value=str(config / "nav2.yaml")),
        DeclareLaunchArgument("urdf", default_value="", description="URDF for robot_state_publisher, if needed"),
        DeclareLaunchArgument("map", default_value="", description="Path to a map YAML built on the actual site"),
        DeclareLaunchArgument("navigation", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("slam", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("autostart", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("output", default_value="~/.local/share/argus/recordings"),
        DeclareLaunchArgument("mic_model", default_value=""),
        OpaqueFunction(function=setup),
    ])
