# transform_merger

Supports: ROS 1, ROS 2

## Description

Publishes the transforms of `/tf` together at a low rate, to reduce the traffic of `/tf` to a remote PC (see [topic_buffer](topic_buffer.md)).
Each message has the latest transform of each child frame received since the previous one;
a frame published more slowly than `~loop_hz` is missing from some of the messages.

## Usage

```bash
rosrun jsk_topic_tools transform_merger _loop_hz:=1.0
ros2 run jsk_topic_tools transform_merger --ros-args -p loop_hz:=1.0
```

## Subscribed Topics

* `/tf` (`tf2_msgs/TFMessage`)

## Published Topics

* `/tf_merged` (`tf2_msgs/TFMessage`): the merged transforms.

## Parameters

* `~loop_hz` (`double`, default: `1.0`): publishing rate [Hz].
* `~transform_config` (dict, ROS 1 only): `{ignore_tf: [child frames]}`, the child frames not to publish.

## Sample

```bash
roslaunch jsk_topic_tools tf_buffer_server.launch
```
