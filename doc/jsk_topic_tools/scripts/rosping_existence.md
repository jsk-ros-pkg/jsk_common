# rosping_existence.py

Supports: ROS 1

## Description

Checks whether the given nodes exist by pinging them, and publishes the result to the diagnostics.
It can also say which nodes are dead.

## Usage

```bash
rosrun jsk_topic_tools rosping_existence.py /node_1 [/node_2 ...]
```

## Published Topics

* `/diagnostics` (`diagnostic_msgs/DiagnosticArray`): "node existence".
* `/robotsound` (`sound_play/SoundRequest`): when `~speak` is `true` and a node is dead.

## Parameters

* `~speak` (`bool`, default: `false`): says the dead nodes by `/robotsound`.
* `~speak_text` (`string`, default: `""`): the text to say instead of the names of the dead nodes.
