# Block

Supports: ROS 1

## Description

Makes a chain of non-lazy nodes lazy.
It relays `~input` to `~input_original`, which the chain subscribes, and the output of the chain, `~output_original`, to `~output`.
It subscribes `~input` and `~output_original` only while `~output` has subscribers.

## Usage

It runs as a nodelet, `jsk_topic_tools/Block`, or as a standalone executable, `block`.

```bash
rosrun jsk_topic_tools block ~input:=/points ~input_original:=/chain/input ~output_original:=/chain/output ~output:=/points_processed
rosrun nodelet nodelet load jsk_topic_tools/Block <manager> ~input:=/points ~input_original:=/chain/input ~output_original:=/chain/output ~output:=/points_processed
```

## Subscribed Topics

* `~input` (any type)
* `~output_original` (any type)

## Published Topics

* `~input_original` (the same type as `~input`)
* `~output` (the same type as `~output_original`)

## Parameters

* `~check_rate` (`double`, default: `1.0`): rate of checking the subscribers of `~output` [Hz].
