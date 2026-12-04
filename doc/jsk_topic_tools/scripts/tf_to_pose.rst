=============
tf_to_pose.py
=============

Supports: ROS 1

Description
-----------

Publishes the transform between two frames as ``geometry_msgs/PoseStamped``.
See also `tf_to_transform.py <tf_to_transform.html>`_.

Usage
-----

.. code-block:: bash

  rosrun jsk_topic_tools tf_to_pose.py _src_frame:=base_link _dst_frame:=head_link

Subscribed Topics
-----------------

* ``/tf`` (``tf2_msgs/TFMessage``)

Published Topics
----------------

* ``~output`` (``geometry_msgs/PoseStamped``)

  The pose of ``~dst_frame`` in ``~src_frame``.

Parameters
----------

* ``~src_frame``, ``~dst_frame`` (String, required)

  Frames to compute the relative pose.

* ``~rate`` (Float, default: ``1.0``)

  Publishing rate [Hz].

Sample
------

.. code-block:: bash

  rosrun tf static_transform_publisher 0 0 1 0 0 0 base_link head_link 100
  rosrun jsk_topic_tools tf_to_pose.py _src_frame:=base_link _dst_frame:=head_link
  rostopic echo /tf_to_pose/output
