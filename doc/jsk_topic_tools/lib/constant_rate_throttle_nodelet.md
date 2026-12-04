# ConstantRateThrottle

Supports: ROS 1

![images/lightweight_throttle_nodelet_diagram.svg](images/lightweight_throttle_nodelet_diagram.svg)

## Description

Like [LightweightThrottle](lightweight_throttle_nodelet.md), but publishes at an accurate constant rate.
If `~update_rate` is higher than the rate of the input, it publishes the buffered message again.

## Usage

It runs as a nodelet, `jsk_topic_tools/ConstantRateThrottle`, or as a standalone executable, `constant_rate_throttle`.

```bash
rosrun jsk_topic_tools constant_rate_throttle ~input:=/camera/image_raw _update_rate:=1.0
rosrun nodelet nodelet load jsk_topic_tools/ConstantRateThrottle <manager> ~input:=/camera/image_raw _update_rate:=1.0
```

## Subscribed Topics

* `~input` (any type): the topic to throttle.

## Published Topics

* `~output` (the same type as `~input`): the throttled topic.

## Parameters

* `~update_rate` (`double`, default: `1.0`): publishing rate [Hz]. It can be changed by `dynamic_reconfigure`.
* `~duration_message_valid` (`double`, default: `1.0`): does not publish the buffered message older than this [s].

## Sample

```bash
roslaunch jsk_topic_tools sample_constant_rate_nodelet.launch
```
