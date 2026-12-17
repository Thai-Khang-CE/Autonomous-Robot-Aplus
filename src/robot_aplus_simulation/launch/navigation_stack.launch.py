"""Launch a minimal Nav2 stack whose only actuator route is the safety candidate topic."""

import json
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node, SetParameter
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def start_container(context, *, container_name):
    # The Jazzy context destroys lifecycle callbacks after unloading components.
    # Keep the callback's library mapped until the container process exits.
    lifecycle_lib = Path(get_package_prefix("nav2_lifecycle_manager")) / "lib"
    libraries = [lifecycle_lib / "libnav2_lifecycle_manager_core.so"]
    if LaunchConfiguration("retain_behavior_plugins").perform(context) == "True":
        library_dir = Path(get_package_prefix("nav2_behaviors")) / "lib"
        # TimedBehavior creates managed publishers whose weak-pointer control
        # blocks can outlive the plugin loader during Jazzy container teardown.
        libraries.extend(
            library_dir / f"libnav2_{behavior}_behavior.so"
            for behavior in ("spin", "back_up", "drive_on_heading", "assisted_teleop", "wait")
        )
    for library in libraries:
        if not library.is_file():
            raise RuntimeError(f"Cannot retain the Nav2 container library {library}")
    preload = ":".join([*map(str, libraries), *filter(None, [os.environ.get("LD_PRELOAD")])])
    container = Node(
        package="rclcpp_components", executable="component_container_isolated",
        name=container_name, output="screen", additional_env={"LD_PRELOAD": preload},
    )
    exit_status_path = LaunchConfiguration("container_exit_status").perform(context)
    if not exit_status_path:
        return [container]

    def record_exit(event, _context):
        with Path(exit_status_path).open("x", encoding="utf-8") as stream:
            json.dump({
                "pid": event.pid, "returncode": event.returncode,
                "monotonic_ns": time.monotonic_ns(),
            }, stream)
        return None

    return [RegisterEventHandler(OnProcessExit(target_action=container, on_exit=record_exit)), container]


def generate_launch_description():
    bringup_dir = get_package_share_directory("nav2_bringup")
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    navigation_autostart_enabled = LaunchConfiguration("navigation_autostart_enabled")
    use_composition = LaunchConfiguration("use_composition")
    container_name = "stage_c_nav2_container"
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={"autostart": autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": map_yaml,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "container_name": container_name,
        }.items(),
    )
    # Keep the identical plugins, node names and candidate route in both layouts.
    servers = (
        ("nav2_controller", "controller_server", "nav2_controller::ControllerServer", True),
        ("nav2_smoother", "smoother_server", "nav2_smoother::SmootherServer", False),
        ("nav2_planner", "planner_server", "nav2_planner::PlannerServer", False),
        ("nav2_behaviors", "behavior_server", "behavior_server::BehaviorServer", True),
        ("nav2_velocity_smoother", "velocity_smoother", "nav2_velocity_smoother::VelocitySmoother", True),
        ("nav2_collision_monitor", "collision_monitor", "nav2_collision_monitor::CollisionMonitor", False),
        ("nav2_bt_navigator", "bt_navigator", "nav2_bt_navigator::BtNavigator", False),
    )
    lifecycle_parameters = {
        "autostart": navigation_autostart_enabled,
        "node_names": [name for _, name, _, _ in servers],
    }

    def server_remappings(has_velocity_remapping):
        return remappings + ([("cmd_vel", "cmd_vel_nav")] if has_velocity_remapping else [])

    navigation = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            SetParameter("use_sim_time", use_sim_time),
            *[
                Node(package=package, executable=name, name=name, output="screen",
                     parameters=[configured_params], remappings=server_remappings(has_velocity_remapping))
                for package, name, _, has_velocity_remapping in servers
            ],
            Node(
                package="nav2_lifecycle_manager", executable="lifecycle_manager",
                name="lifecycle_manager_navigation", output="screen",
                parameters=[configured_params, lifecycle_parameters],
            ),
        ],
    )
    composed_navigation = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            SetParameter("use_sim_time", use_sim_time),
            LoadComposableNodes(
                target_container=container_name,
                composable_node_descriptions=[
                    *[
                        ComposableNode(
                            package=package, plugin=plugin, name=name,
                            parameters=[configured_params],
                            remappings=server_remappings(has_velocity_remapping),
                        )
                        for package, name, plugin, has_velocity_remapping in servers
                    ],
                    ComposableNode(
                        package="nav2_lifecycle_manager",
                        plugin="nav2_lifecycle_manager::LifecycleManager",
                        name="lifecycle_manager_navigation",
                        parameters=[configured_params, lifecycle_parameters],
                    ),
                ],
            ),
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("map", description="Scenario occupancy map YAML"),
        DeclareLaunchArgument("params_file", description="Bounded Stage C Nav2 parameters"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("navigation_autostart_enabled", default_value=autostart,
                              description="Start navigation automatically or await explicit lifecycle startup"),
        DeclareLaunchArgument("use_composition", default_value="False", choices=["True", "False"]),
        DeclareLaunchArgument("retain_behavior_plugins", default_value="False", choices=["True", "False"]),
        DeclareLaunchArgument("container_exit_status", default_value=""),
        DeclareLaunchArgument("localization_only", default_value="False", choices=["True", "False"]),
        OpaqueFunction(
            function=start_container, kwargs={"container_name": container_name},
            condition=IfCondition(use_composition),
        ),
        localization,
        GroupAction(condition=UnlessCondition(LaunchConfiguration("localization_only")),
                    actions=[navigation, composed_navigation]),
    ])
