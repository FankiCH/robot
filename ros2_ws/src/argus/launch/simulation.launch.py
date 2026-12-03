"""Run a Webots world with the Argus ROS 2 graph."""

import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from launch import LaunchDescription
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.utils import is_wsl

from argus import bringup
from argus.core import EDITOR_CHECKPOINT_RADIUS
from argus.sim_assets import stage_simulation


def start_driver(urdf, port):
    if not is_wsl():
        return WebotsController(robot_name="Argus", port=port,
                                parameters=[{"robot_description": str(urdf)}], output="screen")

    host = os.environ.get("ARGUS_WEBOTS_HOST_IP")
    if not host:
        routes = subprocess.check_output(["ip", "-4", "route", "show", "default"], text=True)
        route = next((line.split() for line in routes.splitlines() if "via" in line.split()), [])
        if not route:
            raise RuntimeError("WSL Windows host not found. Set ARGUS_WEBOTS_HOST_IP.")
        host = route[route.index("via") + 1]
    package = "webots_ros2_driver"
    executable = Path(get_package_share_directory(package)) / "scripts" / "webots-controller"
    return ExecuteProcess(
        name="webots_controller_Argus", output="screen",
        additional_env={"WEBOTS_HOME": get_package_prefix(package)},
        cmd=[str(executable), "--robot-name=Argus", "--protocol=tcp", f"--ip-address={host}",
             f"--port={port}", "ros2", "--ros-args", "-p", f"robot_description:={urdf}"])


def setup(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    def enabled(key):
        return value(key).lower() == "true"

    scene = value("scene")
    installed = bringup.share()
    temporary = TemporaryDirectory(prefix="argus_ros_", ignore_cleanup_errors=True)
    is_patrol = scene == "patrol"
    mapping = is_patrol and enabled("slam")
    fixed_route = is_patrol and not mapping
    editor = fixed_route and enabled("gui") and enabled("editor")
    stage = Path(temporary.name)
    path, driver_urdf = stage_simulation(installed, stage, scene, enabled("demo") and not editor, editor)
    # Keep Webots in real-time mode so ROS callbacks and navigation do not fall
    # behind the simulator. The speedometer can dip below 1x if the host misses
    # the 16 ms budget; switching to Run/Fast would let simulation time outrun
    # the ROS graph instead of fixing that load.
    mode = value("webots_mode")
    webots = WebotsLauncher(world=str(path), gui=enabled("gui"), mode=mode, port=value("port"))
    driver = start_driver(driver_urdf, value("port"))
    stop_sim = RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(
        event=Shutdown(reason="Webots closed"))]))
    stop_driver = RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[EmitEvent(
        event=Shutdown(reason="Argus Webots driver exited"))]))
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())]))
    actions = [stop_sim, stop_driver, cleanup, webots, driver,
               bringup.robot_description(driver_urdf, True)]
    actions += bringup.core_actions(
        True, str(installed / "config" / "simulation.yaml"), value("output"),
        auto_start=fixed_route and not editor and enabled("autostart"), record=is_patrol, model=value("mic_model"),
        mission_overrides={"patrol_configured": fixed_route and not editor, "zone_monitoring": fixed_route,
                           "scene_editor": editor},
        diagnostics=value("diagnostics"))
    if is_patrol:
        map_file = stage / "editor.yaml" if editor else installed / "maps" / "warehouse.yaml"
        nav_params = installed / "config" / "nav2.yaml"
        if editor:
            config = yaml.safe_load(nav_params.read_text(encoding="utf-8"))
            global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
            # Keep clearance for straight passage. DWB and safety check the turning footprint.
            global_map.pop("footprint")
            global_map["robot_radius"] = 0.34
            config["planner_server"]["ros__parameters"]["GridBased"]["tolerance"] = EDITOR_CHECKPOINT_RADIUS - 0.10
            controller = config["controller_server"]["ros__parameters"]
            controller["goal_checker"].update({"xy_goal_tolerance": 0.08, "yaw_goal_tolerance": 3.15, "stateful": False})
            controller["FollowPath"] = {
                "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                "desired_linear_vel": 0.42,
                "lookahead_dist": 0.45,
                "transform_tolerance": 0.50,
                "use_rotate_to_heading": True,
                "rotate_to_heading_min_angle": 0.60,
                "rotate_to_heading_angular_vel": 0.80,
                "use_collision_detection": True,
                "max_allowed_time_to_collision_up_to_carrot": 1.0,
                "use_regulated_linear_velocity_scaling": True,
                "regulated_linear_scaling_min_radius": 0.80,
                "regulated_linear_scaling_min_speed": 0.10,
                "use_cost_regulated_linear_velocity_scaling": True,
                "cost_scaling_dist": 0.45,
                "inflation_cost_scaling_factor": 4.0,
            }
            nav_params = stage / "editor_nav2.yaml"
            nav_params.write_text(yaml.safe_dump(config), encoding="utf-8")
        actions += bringup.navigation(
            True, str(nav_params), str(map_file),
            slam=mapping, initial_pose={"x": -5.85, "y": -3.8, "z": 0., "yaw": 0.}, editor=editor)
    else:
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher",
                            arguments=["--frame-id", "map", "--child-frame-id", "odom"], output="screen"))
    if enabled("rviz"):
        actions.append(bringup.rviz(True))
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("scene", default_value="patrol", choices=["patrol", "lidar", "depth"]),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("demo", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("editor", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("autostart", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("slam", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("output", default_value="~/.local/share/argus/recordings"),
        DeclareLaunchArgument("diagnostics", default_value=""),
        DeclareLaunchArgument("mic_model", default_value=""),
        DeclareLaunchArgument("port", default_value="1234"),
        DeclareLaunchArgument("webots_mode", default_value="realtime", choices=["run", "realtime", "fast"]),
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=setup)])
