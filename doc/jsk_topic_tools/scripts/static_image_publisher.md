# static_image_publisher.py

Supports: ROS 1

## Description

Publishes a sample image (`scipy.misc.face`) at 10 Hz, for testing.

## Usage

```bash
rosrun jsk_topic_tools static_image_publisher.py
```

## Published Topics

* `~output` (`sensor_msgs/Image`, `bgr8`)
