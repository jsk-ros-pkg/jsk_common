# filtered_relay.py

Supports: ROS 1, ROS 2

## Description

Relays `~input` to `~output` only when a Python expression holds, optionally transforming the message.
`rostopic echo` can filter but cannot publish, and `topic_tools/transform` can transform but cannot filter;
this node does both.
On ROS 2, it works through `jsk_ros1_ros2_compat`.

## Usage

```bash
rosrun jsk_topic_tools filtered_relay.py ~input:=/right_endeffector/wrench \
    ~output:=/right_endeffector/force_norm \
    _filter:='numpy.linalg.norm([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z]) > 10.0' \
    _output_type:=geometry_msgs/WrenchStamped _import:="[geometry_msgs, numpy]"

ros2 run jsk_topic_tools filtered_relay.py --ros-args \
    -r '~/input:=/right_endeffector/wrench' \
    -r '~/output:=/right_endeffector/force_norm' \
    -p filter:='numpy.linalg.norm([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z]) > 10.0' \
    -p transform:='float(numpy.linalg.norm([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z]))' \
    -p output_type:=std_msgs/Float32 -p import:="['numpy']"
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `~output` (`~output_type`)

## Parameters

* `~output_type` (`string`, required): the type of `~output`, e.g. `std_msgs/Float32`.
* `~filter` (`string`, default: none): the condition to relay, a Python expression.
  It can use the Python builtins, `topic` (the topic of the message), `m` (the message) and `t` (the time of the message),
  e.g. `m.data == 'hello'` for `std_msgs/String`.
  In a launch file, escape `<` (`&lt;`), `>` (`&gt;`), `&` (`&amp;`), `'` (`&apos;`) and `"` (`&quot;`).
* `~transform` (`string`, default: `m`): a Python expression of `m` to publish.
* `~import` (list of `string`, default: `[]`): Python modules to use in the expressions.

## Sample

Relays the wrenches of `/right_endeffector/wrench` whose force is larger than 10 N to `/right_endeffector/force_norm`.

```bash
roslaunch jsk_topic_tools sample_filtered_relay.launch
```
