# Migrating

## From ROS 1

The ROS 1 version is on the [`ros1`](https://github.com/tue-robotics/node_alive/tree/ros1) branch.

### Packages

The repository has two packages now:

| Package | Contents |
|---|---|
| `node_alive` | `node_alive_server` (ament_python), `launch/server.launch.py`, `parameters/neglect_nodes.yaml` |
| `node_alive_interfaces` | The service, which was in `node_alive` |

### Interfaces

| ROS 1 | ROS 2 |
|---|---|
| `node_alive/ListNodesAlive` | `node_alive_interfaces/srv/ListNodesAlive` |

The fields are the same.

```python
# before
from node_alive.srv import ListNodesAlive

# after
from node_alive_interfaces.srv import ListNodesAlive
```

### Launch files and parameters

The executable, node name, topics (`diagnostics`, `check_alive_nodes`), service (`get_alive_nodes`) and the
parameters `status_prefix` and `update_rate_hz` keep their names.

`node_alive/neglect_nodes` was a global parameter. It is a parameter of the node now, named `neglect_nodes`: the
`node_alive/` prefix only kept the global name apart from other packages. A parameter file gets the ROS 2 wrapping
and the new name. The server ignores the old name, so a file that keeps it neglects no nodes:

```yaml
# before
node_alive/neglect_nodes: ['*rviz*', '*dashboard*']

# after
/**:
  ros__parameters:
    neglect_nodes: ['*rviz*', '*dashboard*']
```

```xml
<!-- before: server.launch -->
<launch>
    <rosparam command="load" file="$(find node_alive)/parameters/neglect_nodes.yaml" />
    <node name="node_alive_server" type="node_alive_server" pkg="node_alive" >
        <param name="status_prefix" value="node_alive" />
        <param name="update_rate_hz" value="0.2" />
    </node>
</launch>
```

```bash
# after
ros2 launch node_alive server.launch.py
```

`update_rate_hz` has to be a double (`0.2`, `1.0`) and positive, otherwise the node doesn't start.

### Changes in behaviour

ROS 1 asked the master for the registered nodes (`rosnode.get_node_names`) and pinged each of them
(`rosnode_ping_all`). ROS 2 has neither a master nor a ping: the server takes the nodes from the ROS graph
(`get_fully_qualified_node_names`). The graph only lists nodes that are alive, so:

| Node | ROS 1 | ROS 2 |
|---|---|---|
| Running | `Alive`, OK | `Alive`, OK |
| Crashed (killed) | `Dead`, ERROR, as long as the master lists it | `Dead`, ERROR, once its DDS lease expired (about 20 s with Fast DDS), until it is back |
| Stopped cleanly | `Removed`, OK, and no longer reported | **`Dead`, ERROR**, until it is back |
| Published on `check_alive_nodes`, never started | `NotStarted`, ERROR | `NotStarted`, ERROR |

ROS 2 can't tell a node that stopped cleanly from a node that crashed: both leave the graph. A node that is expected
to stop, e.g. a challenge or a tool started by hand, has to match one of the `neglect_nodes` patterns, or it
stays an error in the diagnostics. `NodeState.Removed` still exists, but isn't reported anymore.

- Hidden nodes, whose name starts with `_` like the nodes of the `ros2` command line tools, aren't tracked and aren't
  counted. `ros2 node list` doesn't show them either.
- `alive_nodes` and `listed_nodes` of `ListNodesAlive` are the same now: the number of nodes in the graph. In ROS 1
  `listed_nodes` also counted crashed nodes that the master still listed.
- A node name that is in the graph more than once is counted once.
- The diagnostics header no longer has a `seq`, ROS 2 removed it.
- The first diagnostics are published after one update period (5 s by default), not right at the start.

### Removed

- `node_alive_add [launch_file]`: it read the node names from a ROS 1 XML launch file with `roslaunch`. A ROS 2 launch
  file is a Python program, its node names are only known when it runs. No tue-robotics repository used it. To make
  the server report a node that never started, publish its fully qualified name:

  ```bash
  # before
  rosrun node_alive node_alive_add my_robot.launch

  # after, once per node
  ros2 topic pub --once /check_alive_nodes std_msgs/msg/String "data: /my_node"
  ```

- `node_alive.util.get_node_names`, used only by `node_alive_add`, for the same reason.

### Python API

`node_alive.server.NodeAliveServer` is an `rclpy.node.Node` now. The server isn't created after `rospy.init_node`
anymore, and the loop is a timer:

```python
# before
rospy.init_node("node_alive_server")
server = NodeAliveServer()
server.loop()

# after
rclpy.init()
server = NodeAliveServer()  # node name "node_alive_server", other Node arguments as keyword arguments
rclpy.spin(server)
```

| ROS 1 | ROS 2 |
|---|---|
| `NodeAliveServer.loop()` | Removed. A timer calls `publish_diagnostics()` every update period |
| `NodeAliveServer.update_nodes()` | `update_nodes(listed_nodes=None)`: takes the nodes from the graph, or from `listed_nodes` |
| `NodeAliveServer.callback(data)` | `callback(msg)`, which calls the new `track_node(node_name)` |
| `NodeAliveServer.service_callback(req)` | `service_callback(_request, response)`, the rclpy signature |
| Class attributes `tracked_nodes`, `seen_nodes`, ... | Instance attributes, so two servers don't share their lists |
| | New: `NodeAliveServer.node_state(node_name)` and `node_alive.server.is_hidden_node(node_name)` |

### Downstream users in tue-robotics

Found with `gh search code --owner tue-robotics node_alive` (default branches only, 2026-12-26). Not changed by this
migration.

| Repository | File | Needed change |
|---|---|---|
| robot_launch_files | `launch/diagnostics/diagnostics.launch.py` | None: it starts `node_alive_server` with the bringup's neglect file |
| robot_launch_files | `docs/ros2_migration.md` | Its row for `diagnostics/node_alive_neglect_nodes.yaml` says "wrap only"; it needs the rename too |
| amigo_bringup, hero_bringup, sergio_bringup | `parameters/diagnostics/node_alive_neglect_nodes.yaml` | Wrap in `/**: ros__parameters:` and rename `node_alive/neglect_nodes` to `neglect_nodes`, see above |
| amigo_bringup, hero_bringup, sergio_bringup | `parameters/diagnostics/aggegrator.yaml` | None for node_alive: the `node_alive` prefix of the statuses is the same. The file needs the ROS 2 wrapping for the aggregator |
| tue_mobile_ui | `amigo_mobile_ui/app/scripts/ros-connect-amigo.js` | Service type `node_alive/ListNodesAlive` becomes `node_alive_interfaces/srv/ListNodesAlive` |
| pico_bringup | `launch/start_old.launch` | ROS 1 only, includes `server.launch`, which is `server.launch.py` now |
| tue_metapackages | `hero1/package.xml`, `hero2/package.xml` | None: the package name `node_alive` is the same |
| tue-env-targets | `ros-node_alive`, and `amigo-start`, `hero-start`, `sergio-start`, `sergio-user`, `tue-middleware`, `tue-documentation-github`, which depend on it | `ros-node_alive` gets `sub-dir: node_alive` for ROS 2 and the `ros1` branch for noetic, plus the new target `ros-node_alive_interfaces` |
