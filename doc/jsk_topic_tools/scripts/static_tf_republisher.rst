========================
static_tf_republisher.py
========================

Supports: ROS 1

Description
-----------

Republishes ``/tf_static`` recorded in a rosbag file.

Usage
-----

.. code-block:: bash

  rosrun jsk_topic_tools static_tf_republisher.py _file:=<absolute file path to a rosbag file>
  rosrun jsk_topic_tools static_tf_republisher.py <file path to a rosbag file>

Published Topics
----------------

* ``/tf_static`` (``tf2_msgs/TFMessage``), or ``/tf`` if ``~mode_static`` is ``false``.

Parameters
----------

* ``~file`` (String)

  Absolute file path to a rosbag file. The positional argument is prioritized over this parameter.

* ``~mode_static`` (Bool, default: ``true``)

  If ``true``, the static transforms in the rosbag file are published to ``/tf_static``. Otherwise, they are published to ``/tf``.

* ``~publish_rate`` (Float, default: ``10``)

  Publishing rate of ``/tf`` if ``~mode_static`` is ``false``.

Sample
------

.. code-block:: bash

  roslaunch jsk_topic_tools sample_static_tf_republisher.launch
