# ConnectionBasedLifecycleNode (C++)

Supports: ROS 2

## Description

A ROS 2 port of [ConnectionBasedNodelet](connection_based_nodelet.md): an `rclcpp_lifecycle::LifecycleNode`
which subscribes its inputs only while its outputs have subscribers.
The lifecycle transitions are managed internally: the node is active while its outputs have subscribers,
and inactive otherwise, so that a subclass does not need to be aware of the lifecycle.

## Usage

A subclass

1. creates its publishers by `advertise<T>()` in the constructor,
2. calls `onInitPostProcess()` at the end of the constructor,
3. implements `subscribe()` to create the subscriptions of its inputs, and
4. implements `unsubscribe()` to destroy them.

The library is `connection_based_lifecycle_node`, and the header `jsk_topic_tools/connection_based_lifecycle_node.hpp`.

## Parameters

- `always_subscribe` (`bool`, default: `false`): subscribes the inputs even without subscribers of the outputs.
- `verbose_connection` (`bool`, default: `false`): logs the connections.

## Sample

[string_relay_lifecycle_node](../nodes/string_relay_lifecycle_node.md) (`src/string_relay_lifecycle_node.cpp`) is a minimal subclass.
