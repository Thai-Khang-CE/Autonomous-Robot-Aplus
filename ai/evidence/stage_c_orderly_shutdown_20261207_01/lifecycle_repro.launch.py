"""Minimal Nav2 lifecycle composition fixture with no Gazebo or motion."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    compose_manager = LaunchConfiguration("compose_manager")
    parameters = {"autostart": False, "node_names": ["smoother_server"]}
    return LaunchDescription([
        DeclareLaunchArgument("compose_manager", default_value="true"),
        ComposableNodeContainer(
            name="lifecycle_fixture", namespace="",
            package="rclcpp_components", executable="component_container_isolated",
            composable_node_descriptions=[
                ComposableNode(
                    package="nav2_smoother", plugin="nav2_smoother::SmootherServer",
                    name="smoother_server",
                ),
                ComposableNode(
                    package="nav2_lifecycle_manager",
                    plugin="nav2_lifecycle_manager::LifecycleManager",
                    name="lifecycle_manager", parameters=[parameters],
                    condition=IfCondition(compose_manager),
                ),
            ],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager", parameters=[parameters],
            condition=UnlessCondition(compose_manager), output="screen",
        ),
    ])
