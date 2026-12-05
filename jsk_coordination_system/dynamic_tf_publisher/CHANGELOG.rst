^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package dynamic_tf_publisher
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.6 (2026-12-06)
------------------
* Merge pull request #1844 from k-okada/readme-update
* dynamic_tf_publisher: README of the nodes, their ROS 1 / ROS 2 support and the usage
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.5 (2026-11-10)
------------------
* Merge pull request #1841 from k-okada/rosdistro-55117-review
  rosdistro#55117 review: add LICENSE to each package, use SPDX license identifiers
* use SPDX license identifiers (BSD-3-Clause, Apache-2.0) in package.xml
  BSD -> BSD-3-Clause and "Apache License 2.0" -> Apache-2.0 in all
  packages (ros/rosdistro#55117 review: "BSD is ambiguous. The headers
  show the 3-clause variant, so BSD-3-Clause (SPDX) is preferred.").
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* add LICENSE to each package (BSD-3-Clause, jsk_tools: Apache-2.0)
  The ROS2 release review of jsk_common in ros/rosdistro#55117 says
  (https://github.com/ros/rosdistro/pull/55117#issuecomment-6757665510):
  > - [ ] At least one of the following must be present
  >   - [ ] Top level license file: None. There is no LICENSE/COPYING at
  >     the repo root (tree @ cbbd0ab).
  >   - [ ] Per package license files: None. No package directory has a
  >     license file. The license text only appears in source-file headers
  >     (e.g. deprecated_relay.h#L1-L33, BSD-3-Clause, "JSK Lab").
  Since jsk_tools is Apache-2.0 and the others are BSD-3-Clause, add a
  license file to each package instead of one at the top level. The BSD
  ones use the same text as the source headers, "Copyright (c) <year>-,
  JSK Lab" where <year> is when the package.xml was added, and jsk_tools
  has the Apache License 2.0 text from apache.org.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.4 (2026-11-04)
------------------

3.0.3 (2026-11-03)
------------------
* Merge pull request `#1835 <https://github.com/jsk-ros-pkg/jsk_common/issues/1835>`_ from k-okada/ros-version-fallback-ament
  Fix ROS2 buildfarm binary jobs: ROS_VERSION without ros_environment, boost for jsk_topic_tools
* Guess ROS_VERSION from AMENT_PREFIX_PATH when unset, depend on ros_environment
  The ROS2 binary jobs of the buildfarm failed at find_package(catkin): they
  install only the build dependencies, none of which pulls in
  ros_environment, so $ENV{ROS_VERSION} is empty and the fallback at the top
  of CMakeLists.txt chose ROS1.
  - package.xml: add a ROS2 buildtool_depend on ros_environment, which sets
  ROS_VERSION.
  - CMakeLists.txt: when ROS_VERSION is still unset, guess it from
  AMENT_PREFIX_PATH (bloom's ROS2 debian/rules passes it to cmake,
  setup.sh and colcon set the environment variable, catkin never does)
  instead of always assuming ROS1, and warn about it. jsk_tools had no
  fallback at all and gets the same block.
  Applies to jsk_ros1_ros2_compat, jsk_tools, jsk_topic_tools, jsk_common,
  jsk_data, jsk_rosbag_tools, dynamic_tf_publisher, audio_video_recorder and
  image_view2.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Merge pull request `#1833 <https://github.com/jsk-ros-pkg/jsk_common/issues/1833>`_ from k-okada/release-3.0.2
  3.0.2
* Contributors: Kei Okada

3.0.2 (2026-11-02)
------------------
* Merge pull request `#1832 <https://github.com/jsk-ros-pkg/jsk_common/issues/1832>`_ from k-okada/ros2-compat-install-python
  [jsk_ros1_ros2_compat] add jsk_ros1_ros2_compat_install_python() and use it
* [jsk_tools, jsk_data, dynamic_tf_publisher] use jsk_ros1_ros2_compat_install_python() for the ROS2 script install
  jsk_tools, jsk_data and dynamic_tf_publisher each carried the same
  foreach(file(READ)/string(REPLACE)/file(WRITE)) block to give their
  installed ROS2 scripts a python3 shebang. Use the shared helper instead,
  which also regenerates the copy when the source changes (the inline
  blocks ran at configure time only, so a rebuild after editing a script
  installed the stale copy). jsk_ros1_ros2_compat becomes a ROS2
  buildtool_depend; it stays off build_depend so that
  rosidl_auto_generate_interfaces() in dynamic_tf_publisher does not take
  it as an interface dependency.
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.0 (2026-10-29)
------------------
* Merge pull request `#1826 <https://github.com/jsk-ros-pkg/jsk_common/issues/1826>`_ from k-okada/ros2-support
  Add ROS2 support to jsk_ros1_ros2_compat, dynamic_tf_publisher, jsk_topic_tools, jsk_tools, audio_video_recorder, jsk_data, image_view2, jsk_rosbag_tools
* [dynamic_tf_publisher] add ROS2 support
  Single package.xml/CMakeLists.txt branched on $ROS_VERSION, and each
  of tf_publish.py/tf_set.py/tf_reconfigure_publisher.py rewritten as a
  single ROS1/ROS2 dual-support file built on the tf2_ros-based ROS1
  code from the previous commit, so the tf-handling logic itself does
  not need to be duplicated between the two versions:
  - Uses jsk_ros1_ros2_compat's rospy_rclpy_compat.py (get_param, log*,
  create_service, ...) rather than a local copy.
  - CMakeLists.txt: uses rosidl_auto_generate_interfaces() for the ROS2
  message/service generation, sharing the install() script list with
  ROS1's catkin_install_python(). ROS1-original lines inside the
  if("$ENV{ROS_VERSION}" ...) blocks are left at their original
  indentation to minimize diff against master.
  - srv/*.srv: Header -> std_msgs/Header (ROS2 rosidl requires explicit
  package-qualification; equally valid under ROS1).
  - Service callbacks (set_tf/assoc/dissoc/delete/publish_tf) keep their
  original req/res-style argument names, threading.Lock()-based
  locking, and try/except structure -- all ROS-version-independent and
  so left unchanged from the ROS1 original rather than rewritten.
  - tf_reconfigure_publisher.py's ROS2 parameter read is a small helper
  (_ros2_config()) that reuses the same callback() as ROS1's
  dynamic_reconfigure path, instead of duplicating its body.
  - Not carried over to the ROS2 code path (ROS1-only, documented in
  tf_publish.py): the YAML-serialized-parameter restart cache and the
  wait_for_service-based already-running singleton guard.
  - test/tf_publish_launch_test.py: launch_testing coverage for the
  ROS2 path (SetDynamicTF followed by a tf2 lookup_transform).
  - AMENT_IGNORE removed so this package builds under ROS2 (jsk_coordi
  nation_system currently contains only this one package).
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* msg/srv: qualify Header field with std_msgs/ package
  ROS2's rosidl_adapter requires message-type fields to be fully
  package-qualified, rejecting the bare `Header` spelling ROS1's message
  generator has allowed since Header moved from roslib into std_msgs
  (REP 100: https://github.com/ros-infrastructure/rep/blob/master/rep-0100.rst).
  Affects dynamic_tf_publisher's AssocTF/DeleteTF/DissocTF.srv and
  image_view2's MouseEvent.msg/PointArrayStamped.msg.
  Safe for ROS1: genmsg normalizes a bare `Header` field to
  `std_msgs/Header` before computing a message/service's MD5 sum
  (genmsg/msgs.py's resolve_type()), so this text-level change does not
  change the wire-level type or the computed MD5. Verified directly with
  genmsg.gentools.compute_md5() on all five files, before and after this
  change: identical MD5 both ways (also holds regardless of the field's
  original double-space vs single-space separator). Kept as its own
  commit, ahead of ROS2 support proper, since it needs no ROS2-specific
  code to be correct or complete.
* [dynamic_tf_publisher] migrate tf_publish.py/tf_reconfigure_publisher.py from tf to tf2_ros
  tf.TransformListener/tf.TransformBroadcaster are tf1 APIs; tf2_ros
  provides the same functionality and is available under ROS1 too, so
  this is a standalone ROS1-only change, independent of ROS2 support:
  - tf_publish.py: tf.TransformListener + waitForTransform/lookupTransform
  -> tf2_ros.Buffer + TransformListener, using a single lookup_transform
  call (its timeout argument already blocks until the transform is
  available, same as the old wait+lookup pair). The /tf publisher
  switches from tf.msg.tfMessage to tf2_msgs.msg.TFMessage, which is
  wire-compatible (identical fields/md5sum).
  - tf_reconfigure_publisher.py: tf.TransformBroadcaster -> tf2_ros.Trans
  formBroadcaster, which only accepts a TransformStamped (no more
  positional translation/rotation/time/child/parent sendTransform).
  - tf_set.py is unaffected: it only uses tf.transformations (pure
  quaternion math, not part of the tf1/tf2 pub-sub API), so it keeps
  its `tf` dependency.
  - package.xml: add tf2_ros/tf2_msgs as build/exec_depend alongside the
  existing tf dependency.
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* Contributors: Kei Okada

2.2.16 (2025-01-06)
-------------------

2.2.15 (2024-12-13)
-------------------

2.2.14 (2024-12-12)
-------------------

2.2.13 (2023-11-09)
-------------------

* add test to check if dynamic_tf_publisher/sample/sample.launch works (`#1788 <https://github.com/jsk-ros-pkg/jsk_common/issues/1788>`_)

  * fixed to import roslib.message explicitly
  * add test to check if dynamic_tf_publisher/sample/sample.launch works

* [dynamic_tf_publisher] Fix Python shebang for Noetic (`#1775 <https://github.com/jsk-ros-pkg/jsk_common/issues/1775>`_)

* Contributors: Kei Okada, Shingo Kitagawa, Wolfgang Merkt, Koki Amabe

2.2.12 (2022-06-07)
-------------------
* run 2to3 -w -f has_key for python3 compatibility (`#1695 <https://github.com/jsk-ros-pkg/jsk_common/issues/1695>`_)
* install tf_reconfigure_publisher.py (`#1654 <https://github.com/jsk-ros-pkg/jsk_common/issues/1654>`_)
* Contributors: Shingo Kitagawa

2.2.11 (2020-07-10)
-------------------
* Fix for noetic build (`#1648 <https://github.com/jsk-ros-pkg/jsk_common/issues/1648>`_)

  * fix for python3, except, print ....
  * upgrade package.xml to format=3

* Update package name so it does not produce extra lines in rospack list (`#1625 <https://github.com/jsk-ros-pkg/jsk_common/issues/1625>`_)

* Contributors: J-Rojas, Kei Okada

2.2.10 (2018-11-03)
-------------------

2.2.9 (2018-11-02)
------------------

2.2.8 (2018-11-01)
------------------
* Add comment about installation (`#1604 <https://github.com/jsk-ros-pkg/jsk_common/issues/1604>`_)
* Contributors: Yuto Uchimi

2.2.7 (2018-06-27)
------------------

2.2.6 (2018-01-05)
------------------

2.2.5 (2017-06-19)
------------------

2.2.4 (2017-06-14)
------------------
* add ROSIntrupptException, not to show strage message on shutting down (`#1522 <https://github.com/jsk-ros-pkg/jsk_common/pull/1522>`_)
* Contributors: Kei Okada

2.2.3 (2017-03-23)
------------------

2.2.2 (2016-12-30)
------------------

2.2.1 (2016-12-13)
------------------

2.2.0 (2016-10-28)
------------------

2.1.2 (2016-09-14)
------------------

2.1.1 (2016-09-07)
------------------

2.1.0 (2016-09-06)
------------------

2.0.17 (2016-07-21)
-------------------

2.0.16 (2016-06-19)
-------------------

2.0.15 (2016-06-13)
-------------------

2.0.14 (2016-05-14)
-------------------

2.0.13 (2016-04-29)
-------------------

2.0.12 (2016-04-18)
-------------------

2.0.11 (2016-03-20)
-------------------
* remove dynamic_reconfigure.parameter_generator, which only used for rosbuild
* Contributors: Kei Okada

2.0.10 (2016-02-13)
-------------------
* [tf_publisher.py] do not import genpy since it is not used
* [tf_publish.py] remove backward compatibility
* queue_size is new in hydro and necessary from indigo
* Contributors: Eisoku Kuroiwa

2.0.9 (2015-12-14)
------------------

2.0.8 (2015-12-07)
------------------

2.0.7 (2015-12-05)
------------------

2.0.6 (2015-12-02)
------------------

2.0.5 (2015-11-30)
------------------

2.0.4 (2015-11-25)
------------------
* [dynamic_tf_publisher] Moreh helpful debug message and fix several typos
* [dynamic_tf_publisher] Use with to acquire lock
* [dynamic_tf_publisher] Advertise services at the last of initialization
* [dynamic_tf_publisher] Check service collision in launching tf_publish
* Contributors: Ryohei Ueda

2.0.3 (2015-07-24)
------------------

2.0.2 (2015-07-07)
------------------

2.0.1 (2015-06-28)
------------------

2.0.0 (2015-06-19)
------------------

1.0.72 (2015-06-07)
-------------------

1.0.71 (2015-05-17)
-------------------

1.0.70 (2015-05-08)
-------------------

1.0.69 (2015-05-05)
-------------------

1.0.68 (2015-05-05)
-------------------

1.0.67 (2015-05-03)
-------------------

1.0.66 (2015-04-03)
-------------------

1.0.65 (2015-04-02)
-------------------

1.0.64 (2015-03-29)
-------------------

1.0.63 (2015-02-19)
-------------------

1.0.62 (2015-02-17)
-------------------

1.0.61 (2015-02-11)
-------------------

1.0.60 (2015-02-03)
-------------------

1.0.59 (2015-02-03)
-------------------
* Remove rosbuild files
* Contributors: Ryohei Ueda

1.0.58 (2015-01-07)
-------------------

1.0.57 (2014-12-23)
-------------------

1.0.56 (2014-12-17)
-------------------

1.0.55 (2014-12-09)
-------------------
* import empty srv
* add pubish tf service
* Contributors: Yusuke Furuta

1.0.54 (2014-11-15)
-------------------
* Add tf publisher which can be reconfigured by dynamic_reconfigure
* Contributors: Ryohei Ueda

1.0.53 (2014-11-01)
-------------------
* change frequency
* Contributors: Yusuke Furuta

1.0.52 (2014-10-23)
-------------------

1.0.51 (2014-10-20)
-------------------

1.0.50 (2014-10-20)
-------------------

1.0.49 (2014-10-13)
-------------------

1.0.48 (2014-10-12)
-------------------

1.0.47 (2014-10-08)
-------------------

1.0.46 (2014-10-03)
-------------------

1.0.45 (2014-09-29)
-------------------

1.0.44 (2014-09-26)
-------------------

1.0.43 (2014-09-26)
-------------------

1.0.42 (2014-09-25)
-------------------

1.0.41 (2014-09-23)
-------------------

1.0.40 (2014-09-19)
-------------------

1.0.39 (2014-09-17)
-------------------

1.0.38 (2014-09-13)
-------------------

1.0.36 (2014-09-01)
-------------------

1.0.35 (2014-08-16)
-------------------

1.0.34 (2014-08-14)
-------------------
* not publish tf in service call
* Contributors: Yusuke Furuta

1.0.33 (2014-07-28)
-------------------

1.0.32 (2014-07-26)
-------------------

1.0.31 (2014-07-23)
-------------------

1.0.30 (2014-07-15)
-------------------

1.0.29 (2014-07-02)
-------------------

1.0.28 (2014-06-24)
-------------------

1.0.27 (2014-06-10)
-------------------

1.0.26 (2014-05-30)
-------------------

1.0.25 (2014-05-26)
-------------------

1.0.24 (2014-05-24)
-------------------

1.0.23 (2014-05-23)
-------------------

1.0.22 (2014-05-22)
-------------------

1.0.21 (2014-05-20)
-------------------

1.0.20 (2014-05-09)
-------------------

1.0.19 (2014-05-06)
-------------------

1.0.18 (2014-05-04)
-------------------

1.0.17 (2014-04-20)
-------------------

1.0.16 (2014-04-19)
-------------------

1.0.15 (2014-04-19)
-------------------

1.0.14 (2014-04-19)
-------------------

1.0.13 (2014-04-19)
-------------------

1.0.12 (2014-04-18)
-------------------

1.0.11 (2014-04-18)
-------------------

1.0.10 (2014-04-17)
-------------------

1.0.9 (2014-04-12)
------------------

1.0.8 (2014-04-11)
------------------

1.0.4 (2014-03-27)
------------------
* dynamic_tf_publisher: add rospy to depends

1.0.0 (2014-03-05)
------------------
* set all package to 1.0.0
* catkinize dynamic_tf_publisher
* revert commit rev 5550
* set use cache false by default
* add parameter to select whether to use cache or not
* fix the bug in dynamic_tf_publisher package
* see ROS_DISTRO to use genpy.message or roslib.message (old API)
* save tf-chain in rosparm, in case of when tf_publisher is respawned
* roslib/Header is old style
* debug delete callback to work /delete_tf service
* publish tfMessage to ~tf, because it will ease debugging,
  and add some debug print in assoc callback
* DissocTFRequest does not have child_frame, it has frame_id slot
* add delete tf service
* fix error check of assocTF
* fix bag when assoc service called again
* do not accept set_dynamic_tf service for assocd frames
* mv jtalk and pddl to 3rdparty directory
* Contributors: Ryohei Ueda, Kei Okada, Manabu Saito, Yusuke Furuta, kazuto
