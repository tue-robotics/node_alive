# node_alive

[![CI](https://github.com/tue-robotics/node_alive/actions/workflows/main.yml/badge.svg)](https://github.com/tue-robotics/node_alive/actions/workflows/main.yml)

`node_alive_server` checks if all nodes in the ROS graph are still alive, and publishes the state of each node on the
`diagnostics` topic. Every node that is in the graph is tracked, except hidden nodes and the nodes that match one of
the `node_alive/neglect_nodes` patterns. A tracked node is alive while it is in the graph, and dead once it left it.
Nodes that should be running can also be published on the `check_alive_nodes` topic, a node that never was in the
graph did not start.

```bash
ros2 launch node_alive server.launch.py
ros2 topic pub --once /check_alive_nodes std_msgs/msg/String "data: /my_node"
ros2 service call /get_alive_nodes node_alive_interfaces/srv/ListNodesAlive
```

| Package | Contents |
|---|---|
| `node_alive` | `node_alive_server`, its launch file and the default nodes to neglect |
| `node_alive_interfaces` | The `ListNodesAlive` service |

Coming from ROS 1? See [MIGRATION.md](MIGRATION.md). The ROS 1 version is on the
[`ros1`](https://github.com/tue-robotics/node_alive/tree/ros1) branch.
