# StealthRelay

Supports: ROS 1

## Description

Relays `~input` to `~output` like `topic_tools/relay`, but only while `~monitor_topic` is subscribed by other nodes.

When `~input` and `~monitor_topic` are the same topic (the default), it looks as if this node subscribes `~input`
only while other nodes subscribe it, i.e. without counting its own subscription.

## Usage

It runs as a nodelet, `jsk_topic_tools/StealthRelay`, or as a standalone executable, `stealth_relay`.

```bash
rosrun jsk_topic_tools stealth_relay ~input:=/camera/image_raw ~output:=/camera/image_raw/relay
rosrun nodelet nodelet load jsk_topic_tools/StealthRelay <manager> ~input:=/camera/image_raw ~output:=/camera/image_raw/relay
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `~output` (the same type as `~input`)

## Parameters

* `~monitor_topic` (`string`, default: `~input`): the topic whose subscribers are counted.
* `~monitor_rate` (`double`, default: `1.0`): period of checking the subscribers of `~monitor_topic` [s] (despite the name, not a rate).
* `~enable_monitor` (`bool`, default: `true`): if `false`, it behaves as `Relay`.
* `~queue_size` (`int`, default: `1`): queue size of `~input`.
* `~use_multithread_callback` (`bool`, default: `true`): uses the multi-threaded node handle.
