from __future__ import annotations

import time
from pathlib import Path
from typing import TYPE_CHECKING

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from node_alive_interfaces.srv import ListNodesAlive
from rclpy.context import Context
from rclpy.parameter import Parameter
from std_msgs.msg import String

from node_alive.server import NodeAliveServer, NodeState, is_hidden_node

if TYPE_CHECKING:
    from collections.abc import Iterator

PARAMETERS_FILE = Path(__file__).parent.parent / "parameters" / "neglect_nodes.yaml"


@pytest.fixture
def context() -> Iterator[Context]:
    """Initialize rclpy in a context of its own."""
    context = Context()
    rclpy.init(context=context)
    yield context
    rclpy.shutdown(context=context)


@pytest.fixture
def server(context: Context) -> Iterator[NodeAliveServer]:
    """Create a server that neglects rviz."""
    node = NodeAliveServer(
        context=context, parameter_overrides=[Parameter("neglect_nodes", Parameter.Type.STRING_ARRAY, ["*rviz*"])]
    )
    yield node
    node.destroy_node()


def states(server: NodeAliveServer) -> dict[str, tuple[bytes, str, str]]:
    """Get the level, message and NodeState of each diagnostic status, by name."""
    return {
        status.name: (status.level, status.message, status.values[0].value)
        for status in server.generate_diagnostic_array().status
    }


def test_is_hidden_node() -> None:
    """Hidden nodes have a base name that starts with an underscore."""
    assert is_hidden_node("/_ros2cli_1234")
    assert is_hidden_node("/robot/_hidden")
    assert not is_hidden_node("/robot/visible_node")
    assert not is_hidden_node("/_namespace/visible_node")


def test_defaults(context: Context) -> None:
    """The parameters have the defaults of ROS 1."""
    node = NodeAliveServer(context=context)
    try:
        assert node.get_name() == "node_alive_server"
        assert node.neglect_nodes == []
        assert node.status_prefix == "node_alive"
        assert node.loop_rate_hz == pytest.approx(0.2)
    finally:
        node.destroy_node()


def test_parameters_file(context: Context) -> None:
    """The parameters file of this package sets the nodes to neglect."""
    node = NodeAliveServer(context=context, cli_args=["--ros-args", "--params-file", PARAMETERS_FILE.as_posix()])
    try:
        assert node.neglect_nodes == ["*rviz*", "*dashboard*", "*amigo_teleop*"]
    finally:
        node.destroy_node()


def test_old_parameter_name_is_ignored(context: Context) -> None:
    """The ROS 1 name node_alive/neglect_nodes doesn't neglect any node."""
    node = NodeAliveServer(
        context=context,
        parameter_overrides=[Parameter("node_alive/neglect_nodes", Parameter.Type.STRING_ARRAY, ["*rviz*"])],
    )
    try:
        assert node.neglect_nodes == []
        assert not node.is_neglected_node("/rviz")
    finally:
        node.destroy_node()


def test_invalid_update_rate(context: Context) -> None:
    """An update rate that isn't positive is refused."""
    with pytest.raises(ValueError, match="update_rate_hz"):
        NodeAliveServer(context=context, parameter_overrides=[Parameter("update_rate_hz", value=0.0)])


def test_track_listed_nodes(server: NodeAliveServer) -> None:
    """Nodes in the graph are tracked once, except hidden and neglected nodes."""
    server.update_nodes(["/a", "/robot/b", "/a", "/robot/rviz", "/_ros2cli_1234"])
    assert server.tracked_nodes == ["/a", "/robot/b"]
    assert server.listed_nodes == ["/a", "/robot/b", "/robot/rviz"]
    assert server.alive_nodes == server.listed_nodes
    assert states(server) == {
        "node_alive/a": (DiagnosticStatus.OK, "is alive", NodeState.Alive.name),
        "node_alive/robot/b": (DiagnosticStatus.OK, "is alive", NodeState.Alive.name),
    }


def test_node_leaves_graph(server: NodeAliveServer) -> None:
    """A node that leaves the graph is dead, until it is back."""
    server.update_nodes(["/a", "/b"])
    server.update_nodes(["/a"])
    assert server.tracked_nodes == ["/a", "/b"]
    assert states(server)["node_alive/b"] == (DiagnosticStatus.ERROR, "is dead", NodeState.Dead.name)

    # A respawned node is alive again
    server.update_nodes(["/a", "/b"])
    assert states(server)["node_alive/b"] == (DiagnosticStatus.OK, "is alive", NodeState.Alive.name)


def test_published_node(server: NodeAliveServer) -> None:
    """A published node that isn't in the graph did not start."""
    server.callback(String(data="/expected"))
    server.callback(String(data="/expected"))
    server.callback(String(data="/rviz"))
    assert server.tracked_nodes == ["/expected"]
    assert states(server) == {
        "node_alive/expected": (DiagnosticStatus.ERROR, "did not start", NodeState.NotStarted.name)
    }

    server.update_nodes(["/expected"])
    assert states(server)["node_alive/expected"] == (DiagnosticStatus.OK, "is alive", NodeState.Alive.name)


def test_service_callback(server: NodeAliveServer) -> None:
    """The service answers with the number of nodes in each list."""
    server.callback(String(data="/expected"))
    server.update_nodes(["/a", "/b", "/rviz"])
    server.update_nodes(["/a", "/rviz"])
    response = server.service_callback(ListNodesAlive.Request(), ListNodesAlive.Response())
    assert response.tracked_nodes == 3
    assert response.seen_nodes == 3
    assert response.alive_nodes == 2
    assert response.listed_nodes == 2


def test_update_from_graph(server: NodeAliveServer) -> None:
    """Without arguments, the nodes are taken from the graph, which has the server itself."""
    deadline = time.monotonic() + 10.0
    while "/node_alive_server" not in server.tracked_nodes and time.monotonic() < deadline:
        server.update_nodes()
        time.sleep(0.1)
    assert "/node_alive_server" in server.tracked_nodes
    assert server.node_state("/node_alive_server") == NodeState.Alive
