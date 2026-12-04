# jsk_topic_tools

Utilities to relay, throttle, filter, buffer and inspect ROS topics.
The package provides nodes, nodelets and scripts, and base classes for writing nodes that subscribe to their inputs
only while their outputs are subscribed.

## Nodes and scripts

### topic_buffer_server / topic_buffer_client (ROS 1)

Buffer topics over a slow network: the client on the remote PC republishes the topics of the server on the robot with the `_buffered` suffix, and the network carries the messages only at a low rate, on the requests of the client or periodically. [doc](../doc/jsk_topic_tools/nodes/topic_buffer.md)

### transform_merger (ROS 1 / ROS 2)

Publishes the transforms of `/tf` received in each period together on `/tf_merged` at a low rate. [doc](../doc/jsk_topic_tools/nodes/transform_merger.md)

### filtered_relay.py (ROS 1 / ROS 2)

Relays `~input` to `~output` only when a Python expression holds, optionally transforming the message. [doc](../doc/jsk_topic_tools/scripts/filtered_relay.md)

### array_to_heatmap.py (ROS 1 / ROS 2)

Converts a numeric `std_msgs/*MultiArray` or a single-channel `sensor_msgs/Image` into a colored heatmap image. [doc](../doc/jsk_topic_tools/scripts/array_to_heatmap.rst)

### static_transform_pose_stamped (ROS 1 / ROS 2)

Applies a fixed offset to every `geometry_msgs/PoseStamped` of a topic. [doc](../doc/jsk_topic_tools/nodes/static_transform_pose_stamped.md)

### string_relay_lifecycle_node (ROS 2)

Relays `std_msgs/String` only while the output is subscribed; an example of `ConnectionBasedLifecycleNode`. [doc](../doc/jsk_topic_tools/nodes/string_relay_lifecycle_node.md)

### boolean_node.py (ROS 1)

Publishes `or`, `and`, `not` and `xor` of conditions on several topics. [doc](../doc/jsk_topic_tools/scripts/boolean_node.rst)

### synchronize_republish.py (ROS 1)

Republishes several topics with exact or approximate synchronization. [doc](../doc/jsk_topic_tools/scripts/synchronize_republish.rst)

### is_synchronized (ROS 1)

Checks whether the given topics are synchronized. [doc](../doc/jsk_topic_tools/scripts/is_synchronized.rst)

### rostopic_connection_list (ROS 1)

Lists the topic connections between hosts. [doc](../doc/jsk_topic_tools/scripts/rostopic_connection_list.md)

### static_tf_republisher.py (ROS 1)

Republishes `/tf_static` recorded in a rosbag. [doc](../doc/jsk_topic_tools/scripts/static_tf_republisher.rst)

### tf_to_pose.py / tf_to_transform.py (ROS 1)

Publish the transform between two frames as `PoseStamped` / `TransformStamped`. [doc](../doc/jsk_topic_tools/scripts/tf_to_pose.rst), [doc](../doc/jsk_topic_tools/scripts/tf_to_transform.rst)

### transform_wrench.py (ROS 1)

Transforms a `WrenchStamped` into another frame. [doc](../doc/jsk_topic_tools/scripts/transform_wrench.rst)

### pose_stamped_publisher.py (ROS 1)

Publishes a static `PoseStamped`. [doc](../doc/jsk_topic_tools/scripts/pose_stamped_publisher.md)

### joint_state_pruner.py (ROS 1)

Republishes `/joint_states` without the velocities and efforts as `/joint_states_pruned`. [doc](../doc/jsk_topic_tools/scripts/joint_state_pruner.md)

### static_image_publisher.py (ROS 1)

Publishes a sample image for testing. [doc](../doc/jsk_topic_tools/scripts/static_image_publisher.md)

### topic_compare.py (ROS 1)

Shows the bandwidth of several topics to compare them. [doc](../doc/jsk_topic_tools/scripts/topic_compare.md)

### topic_statistics.py (ROS 1)

Shows the number, size and bandwidth of the messages of a topic. [doc](../doc/jsk_topic_tools/scripts/topic_statistics.md)

### rosping_existence.py (ROS 1)

Checks whether nodes exist and publishes the result to the diagnostics. [doc](../doc/jsk_topic_tools/scripts/rosping_existence.md)

### bag2csv.py (ROS 1)

Converts the topics of a rosbag into CSV files. [doc](../doc/jsk_topic_tools/scripts/bag2csv.md)

## Nodelets

The nodelets are of ROS 1. Each of them also runs as a standalone executable, e.g. `rosrun jsk_topic_tools lightweight_throttle`.
Most of them are lazy: they subscribe `~input` only while `~output` has subscribers.

### LightweightThrottle (ROS 1)

Like `topic_tools/throttle`, but subscribes the input only while the throttled topic is subscribed. [doc](../doc/jsk_topic_tools/lib/lightweight_throttle_nodelet.md)

### ConstantRateThrottle (ROS 1)

Like `LightweightThrottle`, but publishes at an accurate constant rate. [doc](../doc/jsk_topic_tools/lib/constant_rate_throttle_nodelet.md)

### SynchronizedThrottle (ROS 1)

Throttles several topics synchronously. [doc](../doc/jsk_topic_tools/lib/synchronized_throttle_nodelet.rst)

### Relay / DeprecatedRelay / StringRelay (ROS 1)

Like `topic_tools/relay`, with the lazy mode and latch; `DeprecatedRelay` warns that the topic is deprecated. [doc](../doc/jsk_topic_tools/lib/relay_nodelet.md)

### StealthRelay (ROS 1)

Relays only while the topic is subscribed by other nodes, without counting its own subscription. [doc](../doc/jsk_topic_tools/lib/stealth_relay_nodelet.md)

### Passthrough (ROS 1)

Relays only for a given duration, started and stopped by services. [doc](../doc/jsk_topic_tools/lib/passthrough_nodelet.md)

### MUX (ROS 1)

Like `topic_tools/mux`, but subscribes only the selected topic. [doc](../doc/jsk_topic_tools/lib/mux_nodelet.md)

### Block (ROS 1)

Makes a chain of non-lazy nodes lazy. [doc](../doc/jsk_topic_tools/lib/block_nodelet.md)

### Snapshot (ROS 1)

Publishes a single message each time a service is called. [doc](../doc/jsk_topic_tools/lib/snapshot_nodelet.md)

### HzMeasure (ROS 1)

Publishes the rate of a topic and the diagnostics. [doc](../doc/jsk_topic_tools/lib/hz_measure_nodelet.md)

### VitalCheckerNodelet (ROS 1)

Publishes whether a topic is alive to the diagnostics. [doc](../doc/jsk_topic_tools/lib/vital_checker_nodelet.md)

### standalone_complexed_nodelet (ROS 1)

A nodelet manager which loads the nodelets listed in its parameters, avoiding the unreliable bond between manager and loader processes. [doc](../doc/jsk_topic_tools/lib/standalone_complexed_nodelet.rst)

## Base classes

### ConnectionBasedNodelet (C++, ROS 1)

Subscribes the inputs only while the outputs are subscribed. Being superseded by `nodelet_topic_tools::NodeletLazy`. [doc](../doc/jsk_topic_tools/class/connection_based_nodelet.md)

### DiagnosticNodelet (C++, ROS 1)

A `ConnectionBasedNodelet` which also publishes the diagnostics. [doc](../doc/jsk_topic_tools/class/diagnostic_nodelet.md)

### ConnectionBasedTransport (Python, ROS 1)

The same pattern for rospy nodes. [doc](../doc/jsk_topic_tools/class/python_connection_based_transport.md)

### ConnectionBasedLifecycleNode (C++, ROS 2)

The same pattern for a ROS 2 lifecycle node. [doc](../doc/jsk_topic_tools/class/connection_based_lifecycle_node.md)

## ROS 1 / ROS 2

The package builds for both ROS 1 (catkin) and ROS 2 (ament_cmake); `CMakeLists.txt` branches on `$ENV{ROS_VERSION}`.

| Item | ROS 1 | ROS 2 |
|---|---|---|
| Nodelets `jsk_topic_tools/{ConstantRateThrottle, LightweightThrottle, MUX, Relay, DeprecatedRelay, StealthRelay, Passthrough, Block, Snapshot, HzMeasure, VitalCheckerNodelet, StringRelay, SynchronizedThrottle}` (also as standalone executables `constant_rate_throttle`, `lightweight_throttle`, `mux`, `relay`, `deprecated_relay`, `stealth_relay`, `passthrough`, `block`, `snapshot`, `hz_measure`, `vital_checker`, `string_relay`, `synchronized_throttle`) | yes | - |
| `standalone_complexed_nodelet`, `topic_buffer_server`, `topic_buffer_client` | yes | - |
| `transform_merger`, `static_transform_pose_stamped` | yes | yes |
| C++ library `jsk_topic_tools` (`ConnectionBasedNodelet`, `DiagnosticNodelet`, utilities) | yes | - |
| C++ library `connection_based_lifecycle_node` (`ConnectionBasedLifecycleNode`) | - | yes |
| Component `jsk_topic_tools::StringRelayLifecycleNode` (executable `string_relay_lifecycle_node`) | - | yes |
| Python module `jsk_topic_tools` | yes | yes |
| `array_to_heatmap.py`, `filtered_relay.py` | yes | yes |
| Other scripts (`boolean_node.py`, `is_synchronized`, `rostopic_connection_list`, `synchronize_republish.py`, `static_tf_republisher.py`, `tf_to_pose.py`, `tf_to_transform.py`, `transform_wrench.py`, `pose_stamped_publisher.py`, `static_image_publisher.py`, `joint_state_pruner.py`, `topic_compare.py`, `topic_statistics.py`, `rosping_existence.py`, `bag2csv.py`) | yes | - |
| Launch files in `launch/` and `sample/` | yes | - |

There are no ROS 2 launch files; run the ROS 2 executables with `ros2 run jsk_topic_tools <exe>`.

The ROS 2 support is in progress. Feel free to open an issue or a pull request for a tool you need on ROS 2.
