# LightweightThrottle

Supports: ROS 1

![images/lightweight_throttle_nodelet_diagram.svg](images/lightweight_throttle_nodelet_diagram.svg)

## Description

Like `topic_tools/throttle`, but subscribes the input only while the throttled topic is subscribed.
It subscribes the input once at the start, to know its type.
See also [ConstantRateThrottle](constant_rate_throttle_nodelet.md).

## Usage

It runs as a nodelet, `jsk_topic_tools/LightweightThrottle`, or as a standalone executable, `lightweight_throttle`.

```bash
rosrun jsk_topic_tools lightweight_throttle ~input:=/camera/image_raw _update_rate:=1.0
rosrun nodelet nodelet load jsk_topic_tools/LightweightThrottle <manager> ~input:=/camera/image_raw _update_rate:=1.0
```

## Subscribed Topics

* `~input` (any type): the topic to throttle.

## Published Topics

* `~output` (the same type as `~input`): the throttled topic.

## Parameters

* `~update_rate` (`double`, default: `1.0`): publishing rate [Hz]. It can be changed by `dynamic_reconfigure`.

## Sample

`launch/nodelet_sample.launch` (with `openni_launch`).
