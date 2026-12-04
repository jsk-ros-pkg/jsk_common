# topic_statistics.py

Supports: ROS 1

## Description

Subscribes a topic for a while, and shows the number of the messages, their total and average size, and the bandwidth.

## Usage

```bash
rosrun jsk_topic_tools topic_statistics.py [-d DURATION] [-w WINDOW_SIZE] TOPIC
```

* `-d` (default: `5`): measures for this duration [s].
* `-w`: measures this number of messages instead.
