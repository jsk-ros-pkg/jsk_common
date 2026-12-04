# static_transform_pose_stamped

Supports: ROS 1, ROS 2

## Description

Applies a fixed offset to every `geometry_msgs/PoseStamped` on `from_topic` and publishes it on `to_topic`, keeping the header.

## Usage

```bash
rosrun jsk_topic_tools static_transform_pose_stamped x y z yaw pitch roll from_topic to_topic
ros2 run jsk_topic_tools static_transform_pose_stamped x y z yaw pitch roll from_topic to_topic
```

## Subscribed Topics

* `from_topic` (`geometry_msgs/PoseStamped`)

## Published Topics

* `to_topic` (`geometry_msgs/PoseStamped`): the pose with the offset.
