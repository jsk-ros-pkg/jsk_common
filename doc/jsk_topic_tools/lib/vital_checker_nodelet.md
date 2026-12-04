# VitalCheckerNodelet

Supports: ROS 1

## Description

Checks whether `~input` is alive, and publishes the status to `/diagnostics`.
It is a [DiagnosticNodelet](../class/diagnostic_nodelet.md).

## Usage

It runs as a nodelet, `jsk_topic_tools/VitalCheckerNodelet`, or as a standalone executable, `vital_checker`.

```bash
rosrun jsk_topic_tools vital_checker ~input:=/camera/image_raw _title:="camera image"
rosrun nodelet nodelet load jsk_topic_tools/VitalCheckerNodelet <manager> ~input:=/camera/image_raw _title:="camera image"
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `/diagnostics` (`diagnostic_msgs/DiagnosticArray`)

## Parameters

* `~title` (`string`, required): the name in the diagnostics.
* `~vital_rate` (`double`, default: `1.0`): the minimum rate of `~input` to be alive [Hz].

`~use_warn` of [DiagnosticNodelet](../class/diagnostic_nodelet.md) has no effect: `VitalCheckerNodelet` always reports the failure at the `ERROR` level.

## Sample

```bash
roslaunch jsk_topic_tools vital_checker_sample.launch   # with diagnostic_aggregator and rqt_robot_monitor
```
