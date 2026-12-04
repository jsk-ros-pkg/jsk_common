# Relay / DeprecatedRelay / StringRelay

Supports: ROS 1

## Description

`Relay` republishes `~input` to `~output` like `topic_tools/relay`, with the lazy mode (subscribes `~input` only while
`~output` has subscribers) and latch.
`Relay` and `DeprecatedRelay` subscribe `~input` once at the start, to know its type, and publish the diagnostics.

* `DeprecatedRelay` also warns that the output topic is deprecated while it is subscribed, for renaming a topic.
* `StringRelay` relays `std_msgs/String`, an example of [ConnectionBasedNodelet](../class/connection_based_nodelet.md).

## Usage

It runs as a nodelet, `jsk_topic_tools/Relay`, or as a standalone executable, `relay`.

```bash
rosrun jsk_topic_tools relay ~input:=/chatter ~output:=/chatter_relay
rosrun nodelet nodelet load jsk_topic_tools/Relay <manager> ~input:=/chatter ~output:=/chatter_relay
```

`DeprecatedRelay` and `StringRelay` are `deprecated_relay` and `string_relay`.

## Subscribed Topics

* `~input` (any type; `std_msgs/String` for `StringRelay`)

## Published Topics

* `~output` (the same type as `~input`)
* `/diagnostics` (`diagnostic_msgs/DiagnosticArray`, `Relay` and `DeprecatedRelay`)

## Services

* `~change_output_topic` (`jsk_topic_tools/ChangeTopic`, `Relay` and `DeprecatedRelay`): changes the name of the output topic.

## Parameters

* `~always_subscribe` (`bool`, default: `false`): turns off the lazy mode.
* `~latch` (`bool`, default: `false`): publishes `~output` as latched (`Relay`, `DeprecatedRelay`).
* `~vital_rate` (`double`, default: `1.0`): the minimum rate of `~input` for the diagnostics to be OK [Hz] (`Relay`, `DeprecatedRelay`).
