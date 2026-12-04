===================
transform_wrench.py
===================

Supports: ROS 1

.. image:: images/transform_wrench.jpg

Description
-----------

Transforms a ``geometry_msgs/WrenchStamped`` into ``~target_frame_id``.

Usage
-----

.. code-block:: bash

  rosrun jsk_topic_tools transform_wrench.py ~input:=/wrench _target_frame_id:=base_link

Subscribed Topics
-----------------

* ``~input`` (``geometry_msgs/WrenchStamped``)

Published Topics
----------------

* ``~output`` (``geometry_msgs/WrenchStamped``)

  The wrench in ``~target_frame_id``.

Parameters
----------

* ``~target_frame_id`` (String, required)

  Reference frame of the output wrench.

* ``~duration_timeout`` (Float, default: ``0.05``)

  Timeout to look up the transform [s].

Sample
------

.. code-block:: bash

  roslaunch jsk_topic_tools sample_transform_wrench.launch launch_robot_model:=true gui:=true
