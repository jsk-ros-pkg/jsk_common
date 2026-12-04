==================
tf_to_transform.py
==================

Supports: ROS 1

Description
-----------

Publishes the transform between two frames as ``geometry_msgs/TransformStamped``.
Unlike ``geometry_msgs/PoseStamped`` of `tf_to_pose.py <tf_to_pose.html>`_, it carries both the parent and the child frame ids.

Usage
-----

.. code-block:: bash

  rosrun jsk_topic_tools tf_to_transform.py [--duration DURATION] [--rate RATE] [parent_frame_id] [child_frame_id]

Subscribed Topics
-----------------

* ``/tf`` (``tf2_msgs/TFMessage``)

Published Topics
----------------

* ``~output`` (``geometry_msgs/TransformStamped``)

Parameters
----------

The parameters are prioritized over the arguments.

* ``~parent_frame_id``, ``~child_frame_id`` (String)

  Parent and child frame ids.

* ``~duration`` (Float, default: ``1.0``)

  Timeout to resolve the transform [s].

* ``~rate`` (Float, default: ``1.0``)

  Publishing rate [Hz].

Sample
------

.. code-block:: bash

    $ rosrun jsk_topic_tools tf_to_transform.py /base /right_gripper_vacuum_pad_base -d 2.0

    $ rostopic echo /tf_to_transform/output
    header:
      seq: 1
      stamp:
        secs: 1479108976
        nsecs: 799304962
      frame_id: /base
    child_frame_id: /right_gripper_vacuum_pad_base
    transform:
      translation:
        x: 0.614187621295
        y: -0.70974742075
        z: 0.332638443526
      rotation:
        x: 0.0231768305754
        y: 0.764117456951
        z: -0.0773262537191
        w: 0.640006247621
    ---
    header:
      seq: 2
      stamp:
        secs: 1479108978
        nsecs: 799195051
      frame_id: /base
    child_frame_id: /right_gripper_vacuum_pad_base
    transform:
      translation:
        x: 0.61417389684
        y: -0.709704671921
        z: 0.332801975644
      rotation:
        x: 0.0237198976862
        y: 0.764003459868
        z: -0.0768511001916
        w: 0.640179653038
    ---
