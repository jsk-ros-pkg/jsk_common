# topic_buffer_server / topic_buffer_client

Supports: ROS 1

## Description

Buffer topics over a slow network.
`topic_buffer_server` runs on the robot and `topic_buffer_client` on the remote PC.
The client keeps republishing the latest messages locally at a high rate, while the network carries the messages only at a low rate:
the server sends its latest message of each topic when the client requests it (every `~update_rate`), or periodically (`~periodic_rate`),
whether or not the message has changed.

## Usage

```bash
rosrun jsk_topic_tools topic_buffer_server IN_TOPIC1 [IN_TOPIC2 [...]]
rosrun jsk_topic_tools topic_buffer_client /list:=<server_name>/list /update:=<server_name>/update
```

The "rates" of the parameters below are periods in seconds.

### topic_buffer_server

#### Subscribed Topics

* `<topic>` (any type): the topics given as the arguments.
* `~update` (`std_msgs/String`): the name of a topic to publish as `<topic>_update`.

#### Published Topics

* `<topic>_update` (the same type as `<topic>`): published when requested by `~update` (topic or service), or every `~periodic_rate`.

#### Services

* `~list` (`jsk_topic_tools/List`): returns the names of the buffered topics.
* `~update` (`jsk_topic_tools/Update`): publishes `<topic>_update` once, or starts / stops publishing it periodically.

#### Parameters

* `~periodic_rate` (`double`, optional): if set, publishes all the topics at this period.

### topic_buffer_client

#### Subscribed Topics

* `<topic>_update` (any type).

#### Published Topics

* `<topic>_buffered` (the same type as `<topic>_update`).

#### Services

The client calls `/list` and `/update` of the server; remap them to `<server_name>/list` and `<server_name>/update`.

#### Parameters

* `~topics` (list of `string`, optional): topics to buffer. If not set, the client asks `/list` of the server.
* `~update_rate` (`double`, default: `10.0`): requests the updates of all the topics at this period; negative to disable.
* `~fixed_rate` (`double`, optional): republishes `<topic>_buffered` at this period. If not set, at the input rate reported by the server.
  With `~use_service: true`, each update by the service replaces this period with the rate reported by the server;
  to keep it, set `~update_rate: -1` or `~use_service: false`.
* `~periodic_rate` (`double`, optional): asks the server, by the `/update` service, to publish `<topic>_update` at this period.
  It must be longer than the period of the input estimated by the server.
  With `~use_service: true`, the next update by the service stops the periodic publishing of the server;
  to publish only periodically, set `~update_rate: -1` and `~fixed_rate`.
* `~use_service` (`bool`, default: `true`): requests the updates by the `/update` service; if `false`, by the `/update` topic.
* `~latched` (`bool`): advertises `<topic>_buffered` as latched. Set it explicitly: if it is not set, its value is undefined.

## Sample

```bash
# roscpp_tutorials talker/listener through the buffer
roslaunch jsk_topic_tools topic_buffer_server_sample.launch
roslaunch jsk_topic_tools topic_buffer_client_sample.launch   # or topic_buffer_client_param_sample.launch

# /tf merged by transform_merger and relayed to a remote PC
roslaunch jsk_topic_tools tf_buffer_server.launch
roslaunch jsk_topic_tools tf_buffer_client.launch
```

`robot_tf_buffer_server.launch` / `robot_tf_buffer_client.launch` additionally buffer `/joint_states` pruned by
[joint_state_pruner.py](../scripts/joint_state_pruner.md), and run `robot_state_publisher` on the client side.
