===============
jsk_topic_tools
===============

This package includes several useful library for ROS software.

.. toctree::
   :glob:
   :maxdepth: 1
   :caption: nodes

   ./nodes/*

.. toctree::
   :glob:
   :maxdepth: 1
   :caption: nodelets

   ./lib/*

.. toctree::
   :glob:
   :maxdepth: 1
   :caption: scripts

   ./scripts/*

.. toctree::
   :glob:
   :maxdepth: 1
   :caption: base classes

   ./class/*


C++ API documentation
---------------------

Please see `rosdoc <http://docs.ros.org/indigo/api/jsk_topic_tools/html/>`__
To generate documentation locally::

    $ rosdoc_lite `rospack find jsk_topic_tools` -o doc
