# Snapshot

Supports: ROS 1

## Description

Publishes a single message of `~input` to `~output` each time `~request` is called.

## Usage

It runs as a nodelet, `jsk_topic_tools/Snapshot`, or as a standalone executable, `snapshot`.

```bash
rosrun jsk_topic_tools snapshot ~input:=/camera/image_raw
rosrun nodelet nodelet load jsk_topic_tools/Snapshot <manager> ~input:=/camera/image_raw
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `~output` (the same type as `~input`)
* `~output/stamp` (`std_msgs/Time`): the time of publishing `~output`.

## Services

* `~request` (`std_srvs/Empty`): publishes the next message of `~input`.

## Parameters

* `~latch` (`bool`, default: `false`): publishes `~output` as latched.
