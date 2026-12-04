# jsk_topic_tools

Utilities to relay, throttle, filter, buffer and inspect ROS topics.
The package provides a set of nodelets (lazy relays and throttles, mux, passthrough, Hz measurement, ...),
Python nodes and command line tools, and base classes for writing nodes that subscribe to their inputs
only while their outputs are subscribed (`ConnectionBasedNodelet`, `DiagnosticNodelet` in C++,
`ConnectionBasedTransport` in Python, and `ConnectionBasedLifecycleNode` on ROS 2).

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

## USAGE

Each section below describes a tool: what it does, how to run it, its topics, parameters and samples.
`[doc]` links to the reference page with the details.
The nodelets of ROS 1 also run as standalone executables, e.g. `rosrun jsk_topic_tools lightweight_throttle`
(see the table above), or are loaded into a manager: `rosrun nodelet nodelet load jsk_topic_tools/LightweightThrottle <manager>`.
Most of them are lazy: they subscribe `~input` only while `~output` has subscribers.

### topic_buffer_server / topic_buffer_client (ROS 1)

Buffer topics over a slow network. `topic_buffer_server` runs on the robot and `topic_buffer_client` on the remote PC;
the client keeps republishing the latest messages locally, so that the network carries each message only when it is updated.

```bash
rosrun jsk_topic_tools topic_buffer_server IN_TOPIC1 [IN_TOPIC2 [...]]
rosrun jsk_topic_tools topic_buffer_client /list:=<server_name>/list /update:=<server_name>/update
```

**topic_buffer_server**

* Subscribed topics: the topics given as arguments; `~update` (`std_msgs/String`, the name of a topic to publish).
* Published topics: `<topic>_update` (the same type), when requested by `~update` (topic or service) or every `~periodic_rate`.
* Services: `~list` (`jsk_topic_tools/List`, the names of the buffered topics), `~update` (`jsk_topic_tools/Update`).
* Parameters: `~periodic_rate` (period in seconds; if set, publishes all the topics periodically).

**topic_buffer_client**

* Subscribed topics: `<topic>_update`. Calls `/list` and `/update` of the server (remap them as above).
* Published topics: `<topic>_buffered` (the same type).
* Parameters (all optional; the "rates" are periods in seconds):
  * `~topics` (list of strings) -- topics to buffer; if not set, the client asks `/list` of the server.
  * `~update_rate` (default `10.0`) -- requests updates of all the topics at this period; negative to disable.
  * `~fixed_rate` -- republishes `<topic>_buffered` at this period (default: at the input rate reported by the server).
  * `~periodic_rate` -- asks the server, by the `/update` service, to publish `<topic>_update` at this period.
  * `~use_service` (default `true`) -- requests updates by the `/update` service; if `false`, by the `/update` topic.
  * `~latched` (default `false`) -- advertises `<topic>_buffered` as latched.

Samples:

```bash
# roscpp_tutorials talker/listener through the buffer
roslaunch jsk_topic_tools topic_buffer_server_sample.launch
roslaunch jsk_topic_tools topic_buffer_client_sample.launch   # also topic_buffer_client_param_sample.launch

# /tf merged by transform_merger, relayed to a remote PC
roslaunch jsk_topic_tools tf_buffer_server.launch
roslaunch jsk_topic_tools tf_buffer_client.launch
```

`robot_tf_buffer_server.launch` / `robot_tf_buffer_client.launch` additionally buffer pruned `/joint_states`
(`joint_state_pruner.py`) and run `robot_state_publisher` on the client side.

`src/specific_transform_publisher.cpp`, `src/specific_transform_subscriber.cpp` and their sample launch files are not built;
they are left as references.

### transform_merger (ROS 1 / ROS 2)

Keeps the latest transform of each child frame from `/tf` and publishes them together, to reduce the traffic of `/tf`.

* Subscribed topics: `/tf` (`tf2_msgs/TFMessage`).
* Published topics: `/tf_merged` (`tf2_msgs/TFMessage`).
* Parameters: `~loop_hz` (default `1.0`); `~transform_config/ignore_tf` (list of child frames to ignore, ROS 1 only).

```bash
rosrun jsk_topic_tools transform_merger _loop_hz:=1.0
ros2 run jsk_topic_tools transform_merger --ros-args -p loop_hz:=1.0
```

Used by `tf_buffer_server.launch` (see above).

### filtered_relay.py (ROS 1 / ROS 2)

Relays `~input` to `~output` only when a Python expression holds, optionally transforming the message.
[doc](../doc/jsk_topic_tools/scripts/filtered_relay.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (`~output_type`).
* Parameters: `~output_type` (required, e.g. `std_msgs/Float32`); `~filter` (Python expression of `m` the message,
  `t` the time and `topic`; default: relay all); `~transform` (default `m`); `~import` (list of modules for the expressions).

```bash
rosrun jsk_topic_tools filtered_relay.py ~input:=/chatter _output_type:=std_msgs/String _filter:="m.data != ''"
ros2 run jsk_topic_tools filtered_relay.py --ros-args -r '~/input:=/chatter' \
  -p output_type:=std_msgs/String -p filter:="m.data != ''"
```

Sample: `roslaunch jsk_topic_tools sample_filtered_relay.launch` (the norm of a wrench over 10 N).

### array_to_heatmap.py (ROS 1 / ROS 2)

Converts a numeric `std_msgs/*MultiArray` (2 dimensions) or a single-channel `sensor_msgs/Image` into a colored
`bgr8` heatmap image, one square per cell with its value. [doc](../doc/jsk_topic_tools/scripts/array_to_heatmap.rst)

* Subscribed topics: `~input` (the type is discovered, or given by `~input_type`).
* Published topics: `~output` (`sensor_msgs/Image`).
* Parameters: `~cell_size` (`64`), `~show_values` (`true`), `~precision` (`2`), `~colormap` (`jet`),
  `~min_value` / `~max_value` (default: the extrema of each frame), `~rows` / `~cols`, `~frame_id`.

```bash
rosrun jsk_topic_tools array_to_heatmap.py ~input:=/sensor/pressure ~output:=/sensor/pressure/heatmap
ros2 run jsk_topic_tools array_to_heatmap.py --ros-args \
  -r '~/input:=/sensor/pressure' -r '~/output:=/sensor/pressure/heatmap'
```

`jsk_rosbag_tools/add_heatmap.py` adds the heatmap to a rosbag offline.

### static_transform_pose_stamped (ROS 1 / ROS 2)

Applies a fixed offset to every `geometry_msgs/PoseStamped` on `from_topic` and publishes it on `to_topic`.

```bash
rosrun jsk_topic_tools static_transform_pose_stamped x y z yaw pitch roll from_topic to_topic
ros2 run jsk_topic_tools static_transform_pose_stamped x y z yaw pitch roll from_topic to_topic
```

### string_relay_lifecycle_node (ROS 2)

An example of `ConnectionBasedLifecycleNode` (see [Base classes](#base-classes)): relays `std_msgs/String`,
subscribing the input only while the output is subscribed.

* Subscribed topics: `~/input` (`std_msgs/String`).
* Published topics: `~/output` (`std_msgs/String`).
* Parameters: `always_subscribe` (`false`), `verbose_connection` (`false`).

```bash
ros2 run jsk_topic_tools string_relay_lifecycle_node --ros-args -r '~/input:=/chatter' -r '~/output:=/chatter_relay'
```

### LightweightThrottle / ConstantRateThrottle (ROS 1)

Like `topic_tools/throttle`, but subscribes the input only while the throttled topic is subscribed.
`ConstantRateThrottle` publishes at an accurate constant rate, re-publishing the buffered message if `~update_rate`
is higher than the input rate.
[doc](../doc/jsk_topic_tools/lib/lightweight_throttle_nodelet.md), [doc](../doc/jsk_topic_tools/lib/constant_rate_throttle_nodelet.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (the same type).
* Parameters: `~update_rate` (Hz, default `1.0`).

```bash
rosrun jsk_topic_tools lightweight_throttle ~input:=/camera/image_raw ~output:=/camera/image_raw/throttled _update_rate:=1.0
```

Sample: `roslaunch jsk_topic_tools sample_constant_rate_nodelet.launch`.

### SynchronizedThrottle (ROS 1)

Throttles several topics synchronously. [doc](../doc/jsk_topic_tools/lib/synchronized_throttle_nodelet.rst)

* Subscribed topics: `~topics` (up to 8).
* Published topics: `<topic>/<suffix>` for each of `~topics`.
* Parameters: `~topics` (required), `~suffix` (`throttled`), `~update_rate` (`1.0`), `~approximate_sync` (`false`),
  `~use_wall_time` (`false`), `~queue_size` (`100`).

### Relay / DeprecatedRelay / StringRelay (ROS 1)

Like `topic_tools/relay`, with the lazy mode and latch. `DeprecatedRelay` also warns that the output topic is deprecated
while it is subscribed; `StringRelay` relays `std_msgs/String`. [doc](../doc/jsk_topic_tools/lib/relay_nodelet.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (the same type).
* Parameters: `~always_subscribe` (`false`, disables the lazy mode), `~latch` (`false`).

```bash
rosrun jsk_topic_tools relay ~input:=/chatter ~output:=/chatter_relay
```

### StealthRelay (ROS 1)

Relays `~input` only while `~monitor_topic` (default: `~input`) is subscribed by other nodes; it counts the subscribers
of `~monitor_topic` without itself. [doc](../doc/jsk_topic_tools/lib/stealth_relay_nodelet.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (the same type).
* Parameters: `~monitor_topic`, `~monitor_rate` (`1.0`), `~enable_monitor` (`true`), `~queue_size` (`1`),
  `~use_multithread_callback` (`true`).

### Passthrough (ROS 1)

Relays `~input` only for a given duration, started and stopped by services. [doc](../doc/jsk_topic_tools/lib/passthrough_nodelet.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (the same type).
* Services: `~request` and `~stop` (`std_srvs/Empty`), `~request_duration` (`jsk_topic_tools/PassthroughDuration`).
* Parameters: `~default_duration` (seconds, default `10.0`; `0` relays forever).

```bash
roslaunch jsk_topic_tools passthrough_sample.launch
rosservice call /passthrough_sample/request
```

### MUX (ROS 1)

A nodelet version of `topic_tools/mux`, which subscribes only the selected topic.

* Subscribed topics: the selected one of `~topics`.
* Published topics: `~output` (the same type); `~selected` (`std_msgs/String`, latched).
* Services: `~select`, `~add`, `~delete` (`topic_tools/MuxSelect`, `MuxAdd`, `MuxDelete`), `~list_topics` (`topic_tools/MuxList`).
* Parameters: `~topics` (list of strings; the first one is selected).

### Block (ROS 1)

Makes a chain of non-lazy nodes lazy: relays `~input` to `~input_original` and `~output_original` to `~output`,
subscribing them only while `~output` is subscribed.

* Subscribed topics: `~input`, `~output_original`.
* Published topics: `~input_original`, `~output`.
* Parameters: `~check_rate` (Hz, default `1.0`).

### Snapshot (ROS 1)

Publishes a single `~input` message each time `~request` is called.

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (the same type), `~output/stamp` (`std_msgs/Time`).
* Services: `~request` (`std_srvs/Empty`).
* Parameters: `~latch` (`false`).

### HzMeasure (ROS 1)

Measures the rate of `~input`. [doc](../doc/jsk_topic_tools/class/hz_measure_nodelet.md)

* Subscribed topics: `~input` (any type).
* Published topics: `~output` (`std_msgs/Float32`), and the diagnostics.
* Parameters: `~measure_time` (`1.0`), `~message_num` (`-1`), `~warning_hz` (`-1`), `~use_warn` (`false`).

### VitalCheckerNodelet (ROS 1)

Checks whether `~input` is alive and publishes the status to `/diagnostics`.

* Subscribed topics: `~input` (any type).
* Parameters: `~title` (required, the name in the diagnostics), `~vital_rate` (`1.0`), `~use_warn` (`false`).

Sample: `roslaunch jsk_topic_tools vital_checker_sample.launch` (with `diagnostic_aggregator` and `rqt_robot_monitor`).

### standalone_complexed_nodelet (ROS 1)

A nodelet manager which loads the nodelets listed in its own parameters, avoiding the unreliable bond between
manager and loader processes. [doc](../doc/jsk_topic_tools/lib/standalone_complexed_nodelet.rst)

* Parameters: `~nodelets`, `~nodelets_0` ... `~nodelets_99` (lists of `name`, `type`, `remappings`, `if`, `unless`),
  `~candidate_num` (`100`).

Samples: `roslaunch jsk_topic_tools standalone_complexed_nodelet_sample.launch`,
[sample/standalone_complexed_nodelet/simple.launch](sample/standalone_complexed_nodelet/simple.launch).

### boolean_node.py (ROS 1)

Publishes `or`, `and`, `not` and `xor` of several inputs. [doc](../doc/jsk_topic_tools/scripts/boolean_node.rst)

* Subscribed topics: `~input1`, `~input2`, ... (any type, evaluated by `~input<N>_condition`, default `m.data`).
* Published topics: `~output/or`, `~output/and`, `~output/not`, `~output/xor` (`std_msgs/Bool`).
* Parameters: `~number_of_input`, `~input<N>_condition`, `~import`.

Sample: `roslaunch jsk_topic_tools sample_boolean_node.launch`.

### synchronize_republish.py (ROS 1)

Republishes `~topics` with exact or approximate synchronization. [doc](../doc/jsk_topic_tools/scripts/synchronize_republish.rst)

* Subscribed topics: `~topics`.
* Published topics: `~pub_00`, `~pub_01`, ... in the order of `~topics`.
* Parameters: `~topics` (required), `~approximate_sync` (`false`), `~allow_headerless` (`false`), `~queue_size` (`100`), `~slop` (`0.1`).

Sample: `roslaunch jsk_topic_tools sample_synchronize_republish.launch`.

### is_synchronized (ROS 1)

Checks whether the given topics are synchronized. [doc](../doc/jsk_topic_tools/scripts/is_synchronized.rst)

```bash
rosrun jsk_topic_tools is_synchronized [-t TIMEOUT] [-q QUEUE_SIZE] [-a] [--slop SLOP] TOPIC [TOPIC ...]
```

### rostopic_connection_list (ROS 1)

Lists the topic connections between hosts. [doc](../doc/jsk_topic_tools/scripts/rostopic_connection_list.md)

```bash
rosrun jsk_topic_tools rostopic_connection_list [-s SUBSCRIBER_HOST] [-p PUBLISHER_HOST] [--show-nodes]
```

### static_tf_republisher.py (ROS 1)

Republishes `/tf_static` recorded in a rosbag. [doc](../doc/jsk_topic_tools/scripts/static_tf_republisher.rst)

* Published topics: `/tf_static`, or `/tf` if `~mode_static` is `false`.
* Parameters: `~file` (or the first argument), `~mode_static` (`true`), `~publish_rate` (`10`).

Sample: `roslaunch jsk_topic_tools sample_static_tf_republisher.launch`.

### tf_to_pose.py / tf_to_transform.py (ROS 1)

Publish the transform between two frames on `~output`, as `geometry_msgs/PoseStamped` / `TransformStamped`.
([doc](../doc/jsk_topic_tools/scripts/tf_to_pose.rst), [doc](../doc/jsk_topic_tools/scripts/tf_to_transform.rst))

```bash
rosrun jsk_topic_tools tf_to_pose.py _src_frame:=base_link _dst_frame:=head_link
rosrun jsk_topic_tools tf_to_transform.py base_link head_link
```

### transform_wrench.py (ROS 1)

Transforms a `geometry_msgs/WrenchStamped` on `~input` into `~target_frame_id` and publishes it on `~output`.
Parameters: `~target_frame_id` (required), `~duration_timeout` (`0.05`). [doc](../doc/jsk_topic_tools/scripts/transform_wrench.rst)

Sample: `roslaunch jsk_topic_tools sample_transform_wrench.launch`.

### pose_stamped_publisher.py (ROS 1)

Publishes a static `geometry_msgs/PoseStamped` on `~output`. [doc](../doc/jsk_topic_tools/scripts/pose_stamped_publisher.md)

```bash
rosrun jsk_topic_tools pose_stamped_publisher.py x y z roll pitch yaw from_frame rate
```

### Other scripts (ROS 1)

* `joint_state_pruner.py` -- republishes `/joint_states` as `/joint_states_pruned`.
* `static_image_publisher.py` -- publishes a sample image on `~output`.
* `topic_compare.py` -- compares the bandwidth of topics (`-b`, `-m` for bytes, megabytes).
* `topic_statistics.py` -- shows the number, size and bandwidth of the messages of a topic.
* `rosping_existence.py` -- checks the existence of nodes and publishes the result to the diagnostics.
* `bag2csv.py` -- converts the topics of a rosbag into CSV.

## Base classes

* `jsk_topic_tools::ConnectionBasedNodelet` (C++, ROS 1) -- subscribes inputs only while outputs are subscribed;
  subclasses must call `onInitPostProcess()` at the end of `onInit()`. Being superseded by `nodelet_topic_tools::NodeletLazy`.
  [doc](../doc/jsk_topic_tools/class/connection_based_nodelet.md)
* `jsk_topic_tools::DiagnosticNodelet` (C++, ROS 1) -- `ConnectionBasedNodelet` that also publishes diagnostics (`~vital_rate`, `~use_warn`).
  [doc](../doc/jsk_topic_tools/class/diagnostic_nodelet.md)
* `jsk_topic_tools.ConnectionBasedTransport` (Python, ROS 1) -- the same pattern for rospy nodes; implement `subscribe()` / `unsubscribe()`
  and create publishers with `self.advertise()`. [doc](../doc/jsk_topic_tools/class/python_connection_based_transport.md),
  example [sample/simple_image_transport.py](sample/simple_image_transport.py)
* `jsk_topic_tools::ConnectionBasedLifecycleNode` (C++, ROS 2) -- `rclcpp_lifecycle::LifecycleNode` with the same lazy subscription
  behavior; see [src/string_relay_lifecycle_node.cpp](src/string_relay_lifecycle_node.cpp) for a minimal subclass.

## Documentation

Reference pages for each nodelet, script and class are in [doc/jsk_topic_tools](../doc/jsk_topic_tools/index.rst)
([lib](../doc/jsk_topic_tools/lib), [scripts](../doc/jsk_topic_tools/scripts), [class](../doc/jsk_topic_tools/class)).
