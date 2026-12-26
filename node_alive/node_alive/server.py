"""Watchdog that reports on the diagnostics topic whether the nodes in the ROS graph are still alive."""

from __future__ import annotations

import fnmatch
from enum import Enum
from typing import TYPE_CHECKING, Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from node_alive_interfaces.srv import ListNodesAlive
from rclpy.executors import ExternalShutdownException
from rclpy.node import HIDDEN_NODE_PREFIX, Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

if TYPE_CHECKING:
    from collections.abc import Iterable


class NodeState(Enum):
    """Enum for representing the node state with a descriptive name.

    ``Removed`` is kept so the values don't change, but it isn't reported anymore: ROS 2 can't tell a node that
    stopped cleanly from a node that crashed, both leave the graph. Such a node is ``Dead``.
    """

    Alive = 0
    Removed = 1
    NotStarted = 2
    Dead = 3


_STATUS = {
    NodeState.Alive: (DiagnosticStatus.OK, "is alive"),
    NodeState.NotStarted: (DiagnosticStatus.ERROR, "did not start"),
    NodeState.Dead: (DiagnosticStatus.ERROR, "is dead"),
}


def is_hidden_node(node_name: str) -> bool:
    """Check whether a node is hidden, like ``ros2 node list`` does, e.g. the nodes of the ros2 command line tools.

    Args:
        node_name: Fully qualified name of the node

    Returns:
        Whether the base name of the node starts with the hidden node prefix
    """
    return node_name.rsplit("/", 1)[-1].startswith(HIDDEN_NODE_PREFIX)


class NodeAliveServer(Node):
    """Track the nodes in the ROS graph and publish their state as diagnostics.

    A node is tracked from the moment it is in the graph, or is published on ``check_alive_nodes``, unless it matches
    one of the ``node_alive/neglect_nodes`` patterns. A tracked node is alive while it is in the graph. Once it was in
    the graph and left it, it is dead. A node that was published but never in the graph did not start.
    """

    def __init__(self, node_name: str = "node_alive_server", **kwargs: Any) -> None:
        """Declare the parameters and create the publisher, subscriber, service and update timer.

        Args:
            node_name: Name of the node
            **kwargs: Passed to :class:`rclpy.node.Node`
        """
        super().__init__(node_name, **kwargs)

        self.tracked_nodes: list[str] = []  # these nodes will end up in the report
        self.seen_nodes: list[str] = []  # all nodes that have been observed in the graph
        self.alive_nodes: list[str] = []  # nodes that are in the graph now
        # Nodes that are listed in the graph. In ROS 1 the master also listed crashed nodes, the ROS 2 graph only lists
        # nodes that are alive, so this is the same as alive_nodes.
        self.listed_nodes: list[str] = []

        # fn matches of all nodes that need to be neglected
        self.neglect_nodes: list[str] = list(
            self.declare_parameter("node_alive/neglect_nodes", Parameter.Type.STRING_ARRAY)
            .get_parameter_value()
            .string_array_value
        )
        self.status_prefix: str = (
            self.declare_parameter("status_prefix", "node_alive").get_parameter_value().string_value
        )
        self.loop_rate_hz: float = self.declare_parameter("update_rate_hz", 0.2).get_parameter_value().double_value
        if self.loop_rate_hz <= 0:
            msg = f"update_rate_hz must be positive, not {self.loop_rate_hz}"
            raise ValueError(msg)

        self.pub = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.sub = self.create_subscription(String, "check_alive_nodes", self.callback, 10)
        self.srv = self.create_service(ListNodesAlive, "get_alive_nodes", self.service_callback)
        self.timer = self.create_timer(1.0 / self.loop_rate_hz, self.publish_diagnostics)

    def is_neglected_node(self, node_name: str) -> bool:
        """Check whether a node matches one of the ``node_alive/neglect_nodes`` patterns.

        Args:
            node_name: Fully qualified name of the node

        Returns:
            Whether the node is neglected
        """
        return any(fnmatch.fnmatch(node_name, neglect_node) for neglect_node in self.neglect_nodes)

    def track_node(self, node_name: str) -> None:
        """Add a node to the report, unless it is tracked already or neglected.

        Args:
            node_name: Fully qualified name of the node
        """
        if node_name not in self.tracked_nodes and not self.is_neglected_node(node_name):
            self.get_logger().info(f"Added '{node_name}' to node_alive_server")
            self.tracked_nodes.append(node_name)

    def callback(self, msg: String) -> None:
        """Track a node that is expected to be running.

        Args:
            msg: Fully qualified name of the node
        """
        self.track_node(msg.data)

    def service_callback(
        self, _request: ListNodesAlive.Request, response: ListNodesAlive.Response
    ) -> ListNodesAlive.Response:
        """Answer with the number of nodes in each list.

        Args:
            _request: Empty request
            response: Response to fill

        Returns:
            The filled response
        """
        self.get_logger().debug("get_alive_nodes call")
        response.tracked_nodes = len(self.tracked_nodes)
        response.seen_nodes = len(self.seen_nodes)
        response.alive_nodes = len(self.alive_nodes)
        response.listed_nodes = len(self.listed_nodes)
        return response

    def update_nodes(self, listed_nodes: Iterable[str] | None = None) -> None:
        """Update the lists of nodes with the nodes in the graph.

        Hidden nodes are ignored.

        Args:
            listed_nodes: Fully qualified names of the nodes in the graph, by default the nodes in the graph now
        """
        if listed_nodes is None:
            listed_nodes = self.get_fully_qualified_node_names()
        # The graph can list a node name more than once
        self.listed_nodes = list(dict.fromkeys(node for node in listed_nodes if not is_hidden_node(node)))
        for listed_node in self.listed_nodes:
            self.track_node(listed_node)
            if listed_node not in self.seen_nodes:
                self.seen_nodes.append(listed_node)

        # A node that stops, cleanly or by crashing, leaves the graph. A crashed node leaves it once its DDS lease
        # expires.
        self.alive_nodes = list(self.listed_nodes)

    def node_state(self, node_name: str) -> NodeState:
        """Determine the state of a node.

        Args:
            node_name: Fully qualified name of the node

        Returns:
            Alive while the node is in the graph, Dead after it left the graph, NotStarted when it never was in it
        """
        if node_name in self.alive_nodes:
            return NodeState.Alive
        if node_name in self.seen_nodes:
            return NodeState.Dead
        return NodeState.NotStarted

    def generate_diagnostic_array(self) -> DiagnosticArray:
        """Generate a diagnostic status for every tracked node.

        Returns:
            The diagnostics of the tracked nodes
        """
        diagnostic_array = DiagnosticArray()
        diagnostic_array.header.stamp = self.get_clock().now().to_msg()

        for tracked_node in self.tracked_nodes:
            state = self.node_state(tracked_node)
            level, message = _STATUS[state]
            diagnostic_array.status.append(
                DiagnosticStatus(
                    level=level,
                    name=self.status_prefix + tracked_node,
                    message=message,
                    values=[KeyValue(key="NodeState", value=state.name)],
                )
            )

        return diagnostic_array

    def publish_diagnostics(self) -> None:
        """Update the nodes and publish their diagnostics."""
        self.update_nodes()
        self.pub.publish(self.generate_diagnostic_array())


def main() -> None:
    """Run the node_alive_server."""
    rclpy.init()
    server = NodeAliveServer()
    try:
        rclpy.spin(server)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.destroy_node()
        rclpy.try_shutdown()
