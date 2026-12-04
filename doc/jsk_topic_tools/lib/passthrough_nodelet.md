# Passthrough

Supports: ROS 1

## Description

Relays `~input` to `~output` only for a given duration, started and stopped by services.
It does not relay until requested.

## Usage

It runs as a nodelet, `jsk_topic_tools/Passthrough`, or as a standalone executable, `passthrough`.

```bash
rosrun jsk_topic_tools passthrough ~input:=/chatter ~output:=/chatter_passed
rosrun nodelet nodelet load jsk_topic_tools/Passthrough <manager> ~input:=/chatter ~output:=/chatter_passed
```

## Subscribed Topics

* `~input` (any type)

## Published Topics

* `~output` (the same type as `~input`)

## Services

* `~request` (`std_srvs/Empty`): starts relaying for `~default_duration`.
* `~stop` (`std_srvs/Empty`): stops relaying.
* `~request_duration` (`jsk_topic_tools/PassthroughDuration`): starts relaying for the given duration; `0` relays forever.

## Parameters

* `~default_duration` (`double`, default: `10.0`): duration of `~request` [s]; `0` relays forever.

## Sample

```bash
# Terminal 1
roslaunch jsk_topic_tools passthrough_sample.launch
# Terminal 2
rostopic pub /input std_msgs/String "data: 'hello'" -r10
# Terminal 3
rostopic echo /output
# Terminal 4
rosservice call /passthrough_sample/request
rosservice call /passthrough_sample/stop
```
