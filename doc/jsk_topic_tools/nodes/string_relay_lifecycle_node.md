# string_relay_lifecycle_node

Supports: ROS 2

## Description

An example of [ConnectionBasedLifecycleNode](../class/connection_based_lifecycle_node.md):
relays `std_msgs/String`, subscribing `~/input` only while `~/output` has subscribers.
It is also the component `jsk_topic_tools::StringRelayLifecycleNode`.

## Usage

```bash
ros2 run jsk_topic_tools string_relay_lifecycle_node --ros-args -r '~/input:=/chatter' -r '~/output:=/chatter_relay'
```

## Subscribed Topics

* `~/input` (`std_msgs/String`)

## Published Topics

* `~/output` (`std_msgs/String`)

## Parameters

* `always_subscribe` (`bool`, default: `false`): subscribes `~/input` even without subscribers of `~/output`.
* `verbose_connection` (`bool`, default: `false`): logs the connections.
