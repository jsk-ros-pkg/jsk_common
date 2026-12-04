# bag2csv.py

Supports: ROS 1

## Description

Converts the topics of a rosbag into CSV files, one file per topic.

## Usage

```bash
rosrun jsk_topic_tools bag2csv.py [options] BAGFILE
```

* `-a`, `--all`: exports all the topics.
* `-t TOPIC_NAME`, `--topic TOPIC_NAME`: exports this topic; can be given more than once.
* `-O FORMAT`, `--output FORMAT`: the names of the output files; `%t` the topic name, `%s` a sequential number,
  `%d` the date and time, `%u` a UUID.
* `-s START`, `--start-time START`, `-e END`, `--end-time END`: the time range.
* `-n`, `--no-header`: does not write the header line.
* `-f`, `--flatten`: writes the elements of arrays in separate columns.
