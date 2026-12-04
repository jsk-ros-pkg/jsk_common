# HzMeasure

Supports: ROS 1

## Description

Measures the rate of `~input`, and publishes it and the diagnostics.
If the rate is lower than `~warning_hz`, the diagnostics are at the `ERROR` level (`WARN` if `~use_warn` is `true`).

## Usage

It runs as a nodelet, `jsk_topic_tools/HzMeasure`, or as a standalone executable, `hz_measure`.

```bash
rosrun jsk_topic_tools hz_measure ~input:=/camera/image_raw _warning_hz:=10
rosrun nodelet nodelet load jsk_topic_tools/HzMeasure <manager> ~input:=/camera/image_raw _warning_hz:=10
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `~output` (`std_msgs/Float32`): the rate of `~input` [Hz].
* `/diagnostics` (`diagnostic_msgs/DiagnosticArray`)

## Parameters

* `~measure_time` (`double`, default: `1.0`): computes the rate from the number of messages in this time [s].
* `~message_num` (`int`, default: `-1`): if positive, computes the rate from the arrival times of this number of messages instead.
* `~warning_hz` (`double`, default: `-1`): the rate below which the diagnostics fail.
* `~use_warn` (`bool`, default: `false`): reports the failure at the `WARN` level instead of `ERROR`.
