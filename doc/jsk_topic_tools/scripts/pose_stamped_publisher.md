# pose_stamped_publisher.py

Supports: ROS 1

## Description

Publishes a static `geometry_msgs/PoseStamped`.

## Usage

```bash
rosrun jsk_topic_tools pose_stamped_publisher.py x y z roll pitch yaw frame_id rate
```

## Published Topics

* `~output` (`geometry_msgs/PoseStamped`): the pose in `frame_id`, published at `rate` [Hz].
