from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription


def generate_launch_description() -> LaunchDescription:
    """Start the node_alive_server with the default nodes to neglect."""
    return LaunchDescription(
        [
            Node(
                package="node_alive",
                executable="node_alive_server",
                name="node_alive_server",
                parameters=[
                    PathJoinSubstitution([FindPackageShare("node_alive"), "parameters", "neglect_nodes.yaml"]),
                    {"status_prefix": "node_alive", "update_rate_hz": 0.2},
                ],
            )
        ]
    )
