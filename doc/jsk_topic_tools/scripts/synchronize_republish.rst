========================
synchronize_republish.py
========================

Supports: ROS 1

Description
-----------

Republishes multiple topics with exact or approximate synchronization.

Usage
-----

.. code-block:: bash

  rosrun jsk_topic_tools synchronize_republish.py _topics:="[/image, /camera_info]" _approximate_sync:=true

Subscribed Topics
-----------------

* ``~topics``

Published Topics
----------------

* ``~pub_{0>2}``

  ``{0>2}`` is the index of the topic in ``~topics``, for example ``~pub_00``, ``~pub_01``.

Parameters
----------

* ``~topics`` (List of string, required)

  Topics to synchronize.

* ``~approximate_sync`` (Bool, default: ``false``)

  If ``true``, approximate synchronization is used.

* ``~allow_headerless`` (Bool, default: ``false``)

  If ``true``, the ``allow_headerless`` option of the approximate synchronization is enabled.

* ``~queue_size`` (Integer, default: ``100``)

  Queue length for subscribing topics.

* ``~slop`` (Double, default: ``0.1``)

  Allowable misalignment time between the subscribing topics.

Sample
------

.. code-block:: bash

  roslaunch jsk_topic_tools sample_synchronize_republish.launch
