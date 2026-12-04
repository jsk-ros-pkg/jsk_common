# MUX

Supports: ROS 1

## Description

A nodelet version of `topic_tools/mux`: relays the selected one of `~topics` to `~output`.
Unlike `topic_tools/mux`, it subscribes only the selected topic.

## Usage

It runs as a nodelet, `jsk_topic_tools/MUX`, or as a standalone executable, `mux`.

`~topics` is a list, which `_topics:=` of `rosrun` cannot set (it sets a string); set it by `rosparam` or in a launch file.

```bash
rosparam set /mux/topics "[/image_a, /image_b]"
rosrun jsk_topic_tools mux __name:=mux
rosrun nodelet nodelet load jsk_topic_tools/MUX <manager> __name:=mux
```

## Subscribed Topics

* the selected one of `~topics` (any type)

## Published Topics

* `~output` (the same type as the selected topic)
* `~selected` (`std_msgs/String`, latched): the name of the selected topic.

## Services

* `~select` (`topic_tools/MuxSelect`): selects a topic.
* `~add` (`topic_tools/MuxAdd`), `~delete` (`topic_tools/MuxDelete`): adds or deletes a topic.
* `~list_topics` (`topic_tools/MuxList`): returns the topics.

## Parameters

* `~topics` (list of `string`, required): the topics; the first one is selected at the start.

## Sample

`launch/nodelet_sample.launch` (with `openni_launch`).
