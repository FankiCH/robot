"""Common launch components for Webots and physical hardware."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def share(package="argus"):
    return Path(get_package_share_directory(package))


def include(package, filename, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share(package) / "launch" / filename)),
                                    launch_arguments=arguments.items())


def core_actions(sim, profile, output, auto_start=False, record=None, model="", mission_overrides=None,
                 diagnostics=""):
    time_params = {"use_sim_time": sim}
    mission = {**time_params, "auto_start": auto_start}
    if mission_overrides is not None:
        mission.update(mission_overrides)
    recordings = {**time_params, "directory": output}
    if record is not None:
        recordings["record_patrol"] = record
    actions = [
        Node(package="argus", executable="mission", name="argus_mission",
             parameters=[profile, mission], output="screen"),
        Node(package="argus", executable="safety", name="argus_safety",
             parameters=[profile, {**time_params, "diagnostics": diagnostics}], output="screen"),
        Node(package="argus", executable="evidence", name="argus_evidence",
             parameters=[profile, recordings], output="screen"),
        Node(package="argus", executable="voice", name="argus_voice", parameters=[profile], output="screen"),
    ]
    if model:
        actions.append(Node(package="argus", executable="microphone", name="argus_microphone",
                            parameters=[profile, {"model_path": model}], output="screen"))
    return actions


def navigation(sim, params, map_file="", slam=False, initial_pose=None, editor=False):
    time_params = {"use_sim_time": sim}
    if slam:
        localization = [include("slam_toolbox", "online_async_launch.py",
                                use_sim_time=str(sim).lower(),
                                slam_params_file=str(share() / "config" / "slam.yaml"))]
    else:
        if not map_file:
            raise ValueError("Navigation requires map:=/path/to/map.yaml or slam:=true")
        localization_params = {**time_params, "set_initial_pose": initial_pose is not None}
        if initial_pose:
            localization_params.update({f"initial_pose.{k}": v for k, v in initial_pose.items()})
        localization = [
            Node(package="nav2_map_server", executable="map_server", name="map_server",
                 parameters=[time_params, {"yaml_filename": map_file}], output="screen"),
            Node(package="nav2_amcl", executable="amcl", name="amcl",
                 parameters=[params, localization_params], output="screen"),
        ]
        if not editor:
            localization.append(lifecycle("localization", ["map_server", "amcl"], sim))
    nodes = [
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_behaviors", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator"),
    ]
    overrides = {}
    if editor:
        overrides = {
            "bt_navigator": {"default_nav_to_pose_bt_xml": str(share() / "config" / "editor_navigation.xml")},
            "controller_server": {
                "progress_checker.plugin": "nav2_controller::PoseProgressChecker",
                "progress_checker.movement_time_allowance": 1.25,
                "progress_checker.required_movement_radius": 0.05,
                "progress_checker.required_movement_angle": 0.12,
            },
        }
    servers = [
        Node(package=package, executable=name, name=name, parameters=[params, {**time_params, **overrides.get(name, {})}],
             remappings=[("cmd_vel", "/cmd_vel_nav")], output="screen")
        for package, name in nodes
    ]
    return localization + servers + [lifecycle("navigation", [name for _, name in nodes], sim, autostart=not editor)]


def lifecycle(name, nodes, sim, autostart=True):
    return Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                name=f"lifecycle_manager_{name}", output="screen",
                parameters=[{"use_sim_time": sim, "autostart": autostart, "node_names": nodes, "bond_timeout": 8.0}])


def robot_description(urdf, sim):
    return Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                parameters=[{"use_sim_time": sim, "robot_description": Path(urdf).read_text(encoding="utf-8")}],
                output="screen")


def rviz(sim):
    return Node(package="rviz2", executable="rviz2", name="rviz2",
                arguments=["-d", str(share() / "config" / "argus.rviz")],
                parameters=[{"use_sim_time": sim}], output="screen")
