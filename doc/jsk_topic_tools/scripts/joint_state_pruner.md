# joint_state_pruner.py

Supports: ROS 1

## Description

Republishes `/joint_states` without the velocities and efforts, to reduce the traffic to a remote PC.

## Usage

```bash
rosrun jsk_topic_tools joint_state_pruner.py
```

## Subscribed Topics

* `/joint_states` (`sensor_msgs/JointState`)

## Published Topics

* `/joint_states_pruned` (`sensor_msgs/JointState`): with empty `velocity` and `effort`.

## Sample

`robot_tf_buffer_server.launch` (see [topic_buffer](../nodes/topic_buffer.md)).
