^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package jsk_topic_tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.6 (2026-12-06)
------------------
* Merge pull request #1852 from k-okada/rolling-testing
* jsk_topic_tools: transform_merger spins an executor, as the free rclcpp::spin_some() is gone on rolling
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Merge pull request #1851 from k-okada/ros-wiki-migration-jsk_topic_tools
  jsk_topic_tools: migrate the wiki documentation (#1850), a doc page of each tool
* jsk_topic_tools/scripts/filtered_relay.py: give topic and t to ~filter
  Its document and boolean_node.py (jsk_topic_tools.eval_utils) give
  topic and t to the expression, but filtered_relay.py gave only m.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: MUX and SynchronizedThrottle: tell that ~topics is a string
  _topics:= of rosrun sets a string, which they read as no topics.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: VitalCheckerNodelet: report at the WARN level with ~use_warn
  It did not pass the error level of DiagnosticNodelet to
  addDiagnosticErrorSummary(), which reported at the ERROR level.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: topic_buffer_client: ~latched defaults to false
  It was left uninitialized when ~latched was not set.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: HzMeasure warns and measures in 1 s without ~measure_time and ~message_num
  They were left uninitialized.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools/scripts/bag2csv.py: run on Python 3, an error without -O
  - Drop the unused import StringIO, which does not exist on Python 3,
  and replace 'is not -1' with '!= -1' (SyntaxWarning on Python 3).
  - Without -O, it failed on the first message with an AttributeError;
  tell that -O is required instead.  The example is bag%t.csv, since %t
  of /chatter is -chatter.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: topic_buffer sends the messages on requests or periodically, changed or not
  The server publishes its latest message on each request and periodic
  tick without checking whether it changed (pointed out by Copilot).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools/README.md: drop the link to the Sphinx index, invite ROS 2 requests
  The index.rst of doc/jsk_topic_tools is for the Sphinx documentation and
  not readable on GitHub; each section links to the page of its tool.
  Note that the ROS 2 support is in progress, and invite issues and pull
  requests for it.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools/README.md: a short section of each tool with a link to its page
  Move the usage, topics, parameters and samples of each tool to its page
  in doc/jsk_topic_tools, and keep a short description of it in the README,
  under Nodes and scripts, Nodelets and Base classes.  The table of the
  ROS 1 / ROS 2 support is at the end.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools/README.md: a section of each tool under USAGE
  Following the USAGE section of the wiki, describe each tool in a
  section of its own: what it does, how to run it, its topics,
  services, parameters and samples, checked against the sources and
  the reference pages in doc/jsk_topic_tools.  This replaces the
  lists of nodelets and scripts, and the Usage and Launch files
  sections, whose contents are now in the sections of the tools.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools/README.md: merge the wiki contents into the existing sections
  Merge the ROS API of topic_buffer_server / topic_buffer_client from the
  wiki into a section of the README, checked against the sources:
  the parameters (~periodic_rate, ~topics, ~update_rate, ~fixed_rate,
  ~use_service, ~latched, all periods in seconds) and the ~update topic.
  Drop the rest of the wiki contents: transform_merger is already
  described, tf_buffer\_*_sample.launch do not exist (tf_buffer\_*.launch
  do), the wiki repeated the topic_buffer_server heading for the client,
  and specific_transform_publisher / subscriber are not built.  The
  links to docs.ros.org/en/rolling for tf/msg/tfMessage and
  jsk_topic_tools/srv/* do not exist either.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Append jsk_topic_tools README.md migrated from wiki.ros.org
  This content was automatically converted from the ROS Wiki page
  https://wiki.ros.org/jsk_topic_tools (source: pages/jsk_topic_tools/revisions/00000013) into GitHub Markdown format.
* Merge pull request #1844 from k-okada/readme-update
* jsk_topic_tools/README.md: the subscription of StealthRelay, and ~output and ~selected of MUX
  StealthRelay subscribes ~input by a normal subscriber, visible to the graph and to the lazy
  publishers; it counts the subscribers of ~monitor_topic without itself. MUX relays the
  selected topic to ~output, and ~selected is the name of the selected topic (std_msgs/String).
  Pointed out by the review of Copilot.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: README, quote the private remaps of ROS 2
  An unquoted -r ~/input:=/chatter is expanded by the shell to -r $HOME/input:=/chatter,
  which ROS 2 cannot parse ("Couldn't parse remap rule"); quote it, as checked with
  filtered_relay.py on jazzy.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* jsk_topic_tools: README of the nodes, their ROS 1 / ROS 2 support and the usage
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada, Tully Foote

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
* Merge pull request `#1836 <https://github.com/jsk-ros-pkg/jsk_common/issues/1836>`_ from k-okada/filtered-relay-ros2
  [jsk_topic_tools] Add filtered_relay.py for ROS1 and ROS2 (based on `#1757 <https://github.com/jsk-ros-pkg/jsk_common/issues/1757>`_)
* [jsk_topic_tools] filtered_relay: support ROS2
  What does not map one-to-one onto jsk_ros1_ros2_compat, branched on
  ROS_VERSION with the ROS1 code left as is:
  - ROS2 has no AnyMsg: poll the type of ~input with a timer and subscribe
  once it is known (subscribe(), ROS2 only).
  - rclpy's publish() takes one message: publish the ~transform result as
  is if it is an ~output_type message, else build one from its field
  values (rclpy messages take keyword arguments only), as rospy's
  publish(\*res) does. std_msgs/Empty: publish(self.output_class()).
  Add a ROS2 pytest, install the script on ROS2, and a ros2 run example
  in the document.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* [jsk_topic_tools] filtered_relay: use jsk_ros1_ros2_compat
  Replace rospy/roslib calls that have a jsk_ros1_ros2_compat equivalent,
  passing the node (None on ROS1). The ROS1-only parts (rospy.AnyMsg,
  rospy.Subscriber, rospy.resolve_name) are left as they are, so this
  works the same on ROS1. Done mechanically with the sed script in the
  commit message.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* [jsk_topic_tools] filtered_relay: fix e.message for Python 3
  Python 3 exceptions have no .message, so reporting a wrong ~transform
  raised AttributeError. 2to3 does not convert this (it has nothing to
  change in this file), so it is done by hand.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* [jsk_topic_tools/filtered_relay] Add test and document
* [jsk_topic_tools] Add filtered relay
* Merge pull request `#1835 <https://github.com/jsk-ros-pkg/jsk_common/issues/1835>`_ from k-okada/ros-version-fallback-ament
  Fix ROS2 buildfarm binary jobs: ROS_VERSION without ros_environment, boost for jsk_topic_tools
* Merge pull request `#1834 <https://github.com/jsk-ros-pkg/jsk_common/issues/1834>`_ from pazeshun/array-to-heatmap
  [jsk_ros1_ros2_compat, jsk_topic_tools, jsk_rosbag_tools] Add array heatmap tools with ROS 1 and ROS 2 support
* [jsk_topic_tools] package.xml: add boost build_depend for ROS2
  transform_merger and static_transform_pose_stamped include
  boost/shared_ptr.hpp and boost/make_shared.hpp. ROS1 gets boost through
  roscpp and the repository-wide CI gets it from other packages, but the
  buildfarm builds each package with only its own build dependencies, where
  the build fails with "boost/shared_ptr.hpp: No such file or directory".
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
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
* Merge pull request `#1 <https://github.com/jsk-ros-pkg/jsk_common/issues/1>`_ from k-okada/array-to-heatmap-old-distros
  Support indigo/kinetic in array heatmap tools (OpenCV 2.4, numpy < 1.9, rosbag < 1.13)
* [jsk_topic_tools] array_to_heatmap: support OpenCV 2.4 and numpy < 1.9 (indigo)
  indigo's OpenCV 2.4 has no cv2.LINE_AA (cv2.CV_AA, 16) and its numpy
  (< 1.9) no ndarray.tobytes() (tostring()), which failed
  test_array_to_heatmap on the indigo CI.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Add array heatmap tools with ROS 1 and ROS 2 support
  - Render numeric MultiArray and scalar Image topics as heatmap images with optional cell values and configurable color scales
  - Add heatmap topics to bags while preserving original messages, recording timestamps, and connection or QoS metadata
  - Extend the compatibility layer with raw bag I/O and shared message type helpers
  - Add installation rules, documentation, and tests for both ROS versions
* Merge pull request `#1833 <https://github.com/jsk-ros-pkg/jsk_common/issues/1833>`_ from k-okada/release-3.0.2
  3.0.2
* Contributors: Kei Okada, Shun Hasegawa, iory

3.0.2 (2026-11-02)
------------------

3.0.0 (2026-10-29)
------------------
* Merge pull request `#1826 <https://github.com/jsk-ros-pkg/jsk_common/issues/1826>`_ from k-okada/ros2-support
  Add ROS2 support to jsk_ros1_ros2_compat, dynamic_tf_publisher, jsk_topic_tools, jsk_tools, audio_video_recorder, jsk_data, image_view2, jsk_rosbag_tools
* [jsk_topic_tools] add ROS2 support to log_utils.py
  jsk_logdebug/jsk_loginfo/jsk_logwarn/jsk_logerr/jsk_logfatal() and
  their *_throttle() variants keep their exact ROS1 call signature
  (msg-only, no node argument) under ROS2 too, backed by a module-level
  node registered once via jsk_ros1_ros2_compat.log_utils.set_node() --
  the same "reuse the real API" shim pattern used elsewhere in this port.
  The implementation lives in jsk_ros1_ros2_compat/log_utils.py and is
  re-exported here unchanged; warn_no_remap() stays local since it needs
  jsk_topic_tools.name_utils and is ROS1-only anyway
  (rosgraph.names.resolve_name/get_resolved_mappings have no ROS2
  equivalent).
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* [jsk_topic_tools] add ROS2 support to transform_merger/static_transform_pose_stamped
  Single package.xml/CMakeLists.txt branched on $ROS_VERSION (ROS1-
  original lines inside the if("$ENV{ROS_VERSION}" ...) blocks left at
  their original indentation to minimize diff against master). Both
  nodes switch to tf2_msgs::TFMessage (tf::tfMessage's ROS2 spelling,
  available under ROS1 too) so their message-handling logic is shared
  verbatim between versions, and the ROS1/ROS2 self-detection block
  (__has_include probing for <ros/ros.h>, following posedetection_msgs'
  pattern) is factored into jsk_ros1_ros2_compat/compat.h, shared with
  other packages rather than duplicated locally.
  Also drops jsk_topic_tools' package.xml dependency on
  dynamic_tf_publisher: it was only for specific_transform_subscriber.cpp,
  which was never wired into CMakeLists.txt and so was dead code.
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* [jsk_topic_tools] transform_merger: migrate from tf to tf2_msgs
  tf::tfMessage is a deprecated ROS1 typedef alias for tf2_msgs::TFMessage
  (identical fields/md5sum); tf::TransformListener (tfl\_) was unused dead
  code. Switching to tf2_msgs::TFMessage directly, and dropping tf/tf.h,
  tf/transform_listener.h, tf/transform_broadcaster.h and tfl\_, is
  preparation for ROS2 support (tf2_msgs, not the ROS1-only tf1 package,
  is what ROS2 provides), with no behavior change under ROS1.
* specify build_type for ros 1 build
* [GA] enable ros2 CI
* [jsk_topic_tools] relax clang-format test
* [jsk_topic_tools] allow both rclcpp_lifecycle, rclcpp publisher in connection_based_lifecycle_node
* [ros2][jsk_topic_tools] impl connection_based_lifecycle
* Merge pull request `#1828 <https://github.com/jsk-ros-pkg/jsk_common/issues/1828>`_ from k-okada/ci-robustness-master
  CI: reduce flakiness in test_synchronized_throttle and ros-o dependency install
* CI: reduce flakiness in test_synchronized_throttle and ros-o dependency install
  - test_synchronized_throttle.py: rospy.Subscriber("/foo", ...) had no
  queue_size, which rospy treats as unbounded. Under CI load, the
  callback that republishes each /foo message to /baz falls behind
  real time and works through an ever-growing backlog instead of
  keeping pace, so exact-stamp synchronization (test_sync) against
  /bar (throttled straight off /foo, so effectively real-time) never
  catches up -- confirmed by test_sync still failing after 3 full
  retries (~31s) while the approximate-sync tests passed within a
  single ~10s window. Bounding these subscribers to queue_size=1 keeps
  them tracking the latest message instead of the backlog. Also add
  wait_with_retry(): reset the throttle bookkeeping and retry within
  the same test run so a single CI execution can recover from one bad
  window. test_sync_delay is unaffected: it expects the wait to time
  out, so no retry is needed there.
  - config.yml (ros-o job): the generated rosdep-install script ran under
  `bash -xe`, so one package that's momentarily unbuilt on the
  community ros-one repo (its build timing is outside our control)
  aborted the whole script and left every later package uninstalled
  too, cascading into unrelated "not found" build errors. Drop -e so
  each install line runs independently.
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* Contributors: Kei Okada, Yoshiki Obinata

2.2.16 (2025-01-06)
-------------------
* remove inline from ConnectionBaseNodelet::isSubscribed() (`#1812 <https://github.com/jsk-ros-pkg/jsk_common/issues/1812>`_)

  * jsk_peceptino could not find isSubscribed if it is defined as inline
  ```
  usr/lib/x86_64-linux-gnu/libopencv_phase_unwrapping.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_optflow.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_ximgproc.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_video.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_objdetect.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_calib3d.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_features2d.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_flann.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_photo.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_imgproc.so.4.5.4d /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d
  2025-01-05T05:23:12.3723125Z /usr/bin/ld: /tmp/ccUI43It.ltrans0.ltrans.o:(.data.rel.ro+0xc08): undefined reference to jsk_topic_tools::ConnectionBasedNodelet::isSubscribed()'
  2025-01-05T05:23:12.3918628Z /usr/bin/ld: /tmp/ccUI43It.ltrans7.ltrans.o:(.data.rel.ro+0x578): undefined reference to jsk_topic_tools::ConnectionBasedNodelet::isSubscribed()'
  2025-01-05T05:23:12.4099509Z /usr/bin/ld: /tmp/ccUI43It.ltrans14.ltrans.o:(.data.rel.ro+0x178): undefined reference to jsk_topic_tools::ConnectionBasedNodelet::isSubscribed()' follow
  ```

* Contributors: Kei Okada

2.2.15 (2024-12-13)
-------------------

2.2.14 (2024-12-12)
-------------------
* [jsk_topic_tools] add allow_headerless option to synchronize_republish (`#1794 <https://github.com/jsk-ros-pkg/jsk_common/issues/1794>`_)
* use catkin_install_python to install python scripts (`#1805 <https://github.com/jsk-ros-pkg/jsk_common/issues/1805>`_)
* [jsk_topic_tools] Add reset option to use boolean_node with rosbag (`#1796 <https://github.com/jsk-ros-pkg/jsk_common/issues/1796>`_)

* Contributors: Aoi Nakane, Koki Shinjo, Yoshiki Obinata

2.2.13 (2023-11-09)
-------------------
* use hpp instead of deprecated .h pluginlib headers (`#1777 <https://github.com/jsk-ros-pkg/jsk_common/issues/1777>`_)
* Fix for noetic (`#1774 <https://github.com/jsk-ros-pkg/jsk_common/issues/1774>`_)

  * test/test_transform_wrench.test: retry=3, time-limit=15

* add test to check c++14/C++11/C++0x (`#1785 <https://github.com/jsk-ros-pkg/jsk_common/issues/1785>`_)

  * auto lambda for c++14

* add test to compile on 22.04, see `#1770 <https://github.com/jsk-ros-pkg/jsk_common/issues/1770>`_ (`#1773 <https://github.com/jsk-ros-pkg/jsk_common/issues/1773>`_)

  * revert code before C++11
  * <mutex> requries -std=c++11 compile options, but it is not used in source tree
  * avoid boost::bind (esp. global _1)
    it's deprecated to use global _1 from boost for a while now
    and the Debian ROS packages do not provide it anymore.
  * do not specify c++ standard
    it break with current log4cxx which requires c++17.
    No, going forward it's no option to specify the standard anymore.
    And it's not necessary either.
    same fix as https://github.com/jsk-ros-pkg/jsk_common/pull/1773/commits/18e200ca51ac035af3e8ab5955cde2b76fc9c980
  * fixup documentation
    this confused me when I looked through the code.
  * avoid boost::bind (esp. global _1)
    it's deprecated to use global _1 from boost for a while now
    and the Debian ROS packages do not provide it anymore.
  * update pluginlib includes
    the non-hpp headers are deprecated since kinetic

* [test_topic_published.py, boolean_node.py] Enable importing modules (`#1760 <https://github.com/jsk-ros-pkg/jsk_common/issues/1760>`_)
* [jsk_topic_tools/DiagnosticNodelet] Use node name for diagnostic message (`#1762 <https://github.com/jsk-ros-pkg/jsk_common/issues/1762>`_)

  * [jsk_topic_tools/DiagnosticNodelet] Use %.1f for readability
  * [jsk_topic_tools/DiagnosticNodelet] Use node name for diagnostic message

* [jsk_topic_tools] Eval at every timer callback (`#1758 <https://github.com/jsk-ros-pkg/jsk_common/issues/1758>`_)
* Add ConstantRateThrottle Nodelet (`#1748 <https://github.com/jsk-ros-pkg/jsk_common/issues/1748>`_)

  * [jsk_topic_tools] fix timer start flag of ConstantRateThrottleNodelet
  * [jsk_topic_tools] add a test for ConstantRateThrottle
  * [jsk_topic_tools] enalbe c++11 support
  * [jsk_topic_tools] add ConstantRateThrottleNodelet and sample/docs for it.
    [jsk_topic_tools] add constant_rate_throttle_node files
    [jsk_topic_tools] update for constant_rate_throttle_nodelet
    [jsk_topic_tools] add compiling of constant_rate_throttle_nodelet
    [jsk_topic_tools] update constatn_rate_throttle_nodelet
    [jsk_topic_tools] fix class name for ConstantRateThrottle
    [jsk_topic_tools] fix plugin build
    [jsk_topic_tools] update sample for constant_rate_nodelet
    [jsk_topic_tools] fix bugs
    [jsk_topic_tools] add constant_rate_throttle_nodelet docs

* Fixed typo of Software License Agreement. and/o2r to and/or (`#1764 <https://github.com/jsk-ros-pkg/jsk_common/issues/1764>`_)
* [jsk_topic_tools/DiagnosticsNodelet] Enable constructor without name argument (`#1761 <https://github.com/jsk-ros-pkg/jsk_common/issues/1761>`_)

  * [jsk_topic_tools/boolean_node] Use eval_utils's expr_eval and enable import options
  * [jsk_topic_tools] Add eval_utils module to eval Python expression
  * [jsk_topic_tools] Eval at every timer callback

* [jsk_topic_tools/version] Generate jsk_topic_tools_version.h without calling catkin_package_xml. (`#1755 <https://github.com/jsk-ros-pkg/jsk_common/issues/1755>`_)
* [jsk_topic_tools/timered_diagnostics_updater] Use force_update instead of update because of update called using TimeredDiagnosticUpdater's timer (`#1752 <https://github.com/jsk-ros-pkg/jsk_common/issues/1752>`_)

* [jsk_topic_tools/HzMeasureNodelet] Added measure_time param and modified to measure hz in the updateDiagnostics function. (`#1754 <https://github.com/jsk-ros-pkg/jsk_common/issues/1754>`_)

  * [jsk_topic_tools/HzMeasureNodelet] Modified to measure hz in the updateDiagnostics function.
    The hz calculation will be correct even if the topic does not come.
  * [jsk_topic_tools/DiagnosticsNodelet] Enable constructor without name argument
  * [jsk_topic_tools/HzMeasureNodelet] Fixed calculation for hz.
  * [jsk_topic_tools/HzMeasureNodelet] Call popBufferQueue in calculateHz
  * [jsk_topic_tools/HzMeasureNodelet] Fixed timing of scoped_lock to publish /diagnostics. Also, added test for diagnostics
  * [jsk_topic_tools/HzMeasureNodelet] Add test for ~measure_time and ~message_num
  * [jsk_topic_tools/HzMeasureNodelet] Enable ~measure_time param to calculate `hz` from the number of topics received in time in `~measure_time`
  * [jsk_topic_tools/HzMeasureNodelet] Fixed calculation of average_time (buffer\_.size() - 1) to buffer\_.size()
  * [jsk_topic_tools/HzMeasureNodelet] Fixed calculating hz condition

* [jsk_topic_tools] Add header file to check jsk_topic_tools' version (`#1753 <https://github.com/jsk-ros-pkg/jsk_common/issues/1753>`_)

  * [jsk_topic_tools] Don't install *_version.h.in files using FILES_MATCHING PATTERN
  * [jsk_topic_tools] Add header file to check jsk_topic_tools' version

* [jsk_topic_tools] merge topic_buffer tests and loose conditions (`#1739 <https://github.com/jsk-ros-pkg/jsk_common/issues/1739>`_)

  * [jsk_topic_tools] Rename dropped test_topic_buffer's extention to launch
  * [jsk_topic_tools] Commented out test_topic_buffer to loose test conditions

* Add boolean operation nodes (and, or, not) (`#1706 <https://github.com/jsk-ros-pkg/jsk_common/issues/1706>`_)
* [jsk_topic_tools/HzMeasureNodelet] Add diagnostics to monitor hz (`#1743 <https://github.com/jsk-ros-pkg/jsk_common/issues/1743>`_)

* Contributors: Iori Yanokura, Kei Okada, Koki Shinjo, Lucas Walter, Shingo Kitagawa, Yoshiki Obinata, v4hn

2.2.12 (2022-06-07)
-------------------
* [jsk_topic_tools] add non static_tf mode to static_tf_republisher (`#1709 <https://github.com/jsk-ros-pkg/jsk_common/issues/1709>`_)

  * [jsk_topic_tools] add USE_SOURCE_PERMISSIONS
  * [jsk_topic_tools] remove install_sample_data.py
  * [jsk_topic_tools] remove jsk_data from dependencies
  * [jsk_topic_tools] download sample tf data with catkin_download()
  * [jsk_topic_tools] add jsk_data to package.xml
  * [jsk_topic_tools] update static_tf_republisher to add param
  * [jsk_topic_tools] add test for static_tf_republisher
  * [jsk_topic_tools] add sample_static_tf_republisher.launch
  * [jsk_topic_tools] add sample data
  * [jsk_topic_tools] add non static_tf mode

* [jsk_topic_tools/connection_based_transport] Update the time of last_published_time (`#1740 <https://github.com/jsk-ros-pkg/jsk_common/issues/1740>`_)

  * [jsk_topic_tools/connection_based_transport] Make poke function

* [jsk_topic_tools] add rostopic_connection_list `#1699 <https://github.com/jsk-ros-pkg/jsk_common/issues/1699>`_ from knorth55/rostopic-connect-list

  * add -s and -p arguments
  * add rostopic_connection_list

* [jsk_topic_tools/connection_based_transport] Update the time of last_published_time to make it possible to take the difference time between the time of start subscribing and the current time.

* [jsk_topic_tools] Add transform wrench stamped node (`#1724 <https://github.com/jsk-ros-pkg/jsk_common/issues/1724>`_)

  * Add re-calculate transformed wrench
  * Fixed torque calculation
  * [jsk_tools/SynchronizedThrottle] Add test for topic connection test after killing nodes
  * [jsk_tools/SynchronizedThrottle] Add test for topic connection test after killing nodes
  * [jsk_topic_tools] Use np.dot instead of np.matmul for lower numpy
  * [jsk_topic_tools] Add test for transform wrench
  * [jsk_topic_tools] Add sample for transform wrench
  * [jsk_topic_tools] Add transform_wrench.py node
  * [jsk_topic_tools] Add wrench stamped sampled data

* Add test for topic connection test after killing nodes (`#1725 <https://github.com/jsk-ros-pkg/jsk_common/issues/1725>`_)

  * [jsk_tools/SynchronizedThrottle] Add test for topic connection test after killing nodes

* [jsk_topic_tools/diagnostics_nodelet] Poke when start subscribing. (`#1735 <https://github.com/jsk-ros-pkg/jsk_common/issues/1735>`_)

* Loose test failed (`#1734 <https://github.com/jsk-ros-pkg/jsk_common/issues/1734>`_)

  * [jsk_topic_tools/test_topic_buffer_update_rate] Extend duration time for chatter_update for low latency
  * [jsk_topic_tools/test_connection_based] Add wait_for_disconnection param
  * [jsk_topic_tools/test_stealth_relay] Increased stealth relay time and retry count
  * [jsk_topic_tools/test_stealth_relay] Fix test by waiting topic connection istead of rospy.sleep

* [jsk_topic_tools] Add diagnostic transport to ConnectionBasedTransport (`#1711 <https://github.com/jsk-ros-pkg/jsk_common/issues/1711>`_)

  * [jsk_topic_tools/relay_nodelet] Poke when start subscribing
  * [jsk_topic_tools/diagnostics_nodelet] Poke when start subscribing.
  * [jsk_topic_tools] Add checking subscribed topics are published
  * [jsk_topic_tools] Add diagnostics_aggregator to dpendencies
  * [jsk_topic_tools] Delete duplicated test
  * [jsk_topic_tools] Add diagnostics sample and split test
  * [jsk_topic_tools] Fixed diagnositc message
  * [jsk_topic_tools] Add Diagnostic function to  ConnectionBasedTransport
  * Remove vital_checker.py Add _Publisher class to check last published time.
  * [jsk_topic_tools] Add diagnostic transport test
  * [jsk_topic_tools] Add diagnostic transport
  * [jsk_topic_tools] Add timered diagnostic updater for python
  * [jsk_topic_tools] Add vital checker for python

* jsk_topic_tools/CMakeLists.txt: add diagnostic_updater to find_package(catkin (`#1718 <https://github.com/jsk-ros-pkg/jsk_common/issues/1718>`_)

  * jsk_topic_tools/CMakeLists.txt: add diagnostic_updater to find_package(catkin
    jsk_topic_tools fails if we install diagnostic_udpate only within workspace
  ```
  In file included from /home/pi/jsk_catkin_ws/src/jsk_topic_tools-release/include/jsk_topic_tools/relay_nodelet.h:45,
  from /home/pi/jsk_catkin_ws/src/jsk_topic_tools-release/src/relay_nodelet.cpp:35:
  /home/pi/jsk_catkin_ws/src/jsk_topic_tools-release/include/jsk_topic_tools/timered_diagnostic_updater.h:41:10: fatal error: diagnostic_updater/diagnostic_updater.h: No such file or directory
  #include <diagnostic_updater/diagnostic_updater.h>
  ^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  ```

* run 2to3 -w -f has_key for python3 compatibilityf (`#1695 <https://github.com/jsk-ros-pkg/jsk_common/issues/1695>`_)

* [jsk_topic_tools] add static_tf_republisher.py and documentation (`#1667 <https://github.com/jsk-ros-pkg/jsk_common/issues/1667>`_)

  * [jsk_topic_tools] add static_tf_republisher.py and documentation

* Set ccache prefix only for cmake <= 3.4 (`#1694 <https://github.com/jsk-ros-pkg/jsk_common/issues/1694>`_)
* test_topic_buffer_fixed_rate_and_update_rate.te: increase retry to 5 (`#1693 <https://github.com/jsk-ros-pkg/jsk_common/issues/1693>`_)
* * [jsk_topic_tools/master_util.py] add default args to isMasterAlive (`#1684 <https://github.com/jsk-ros-pkg/jsk_common/issues/1684>`_)

  * jsk_tools, jsk_topic_tools] fix urlparse import for python3
  * [jsk_topic_tools] add iputils-ping to package.xml
  * [jsk_topic_tools] fix test_python_master_util
  * [jsk_topic_tools] add test_python_master_util

* jsk_topic_tools/test/test_connection_based_transport.test: increase wait_for_connection from 3 to 10 (`#1692 <https://github.com/jsk-ros-pkg/jsk_common/issues/1692>`_)

* Update jsk_travis to 0.5.21 (`#1691 <https://github.com/jsk-ros-pkg/jsk_common/issues/1691>`_)

  * jsk_topic_tools/test/test_topic_buffer_fixed_rate.test jsk_topic_tools/test/test_topic_buffer.test increase test_duration
  * jsk_topic_tools/test/test_topic_buffer_fixed_rate.test increase test_duration
  * jsk_topic_tools/test/test_topic_buffer_fixed_rate_and_update_rate.test increase test_duration and herror
  * jsk_topic_tools/test/test_topic_buffer_update_rate.test: relax test for GA
  * jsk_topic_tools/test/test_topic_buffer_update_rate.test: relax test for GA
  * jsk_topic_tools/test/test_topic_buffer_fixed_rate.test, jsk_topic_tools/test/test_topic_buffer_update_rate.teste: relax test for GA
  * test_topic_buffer_fixed_rate.test: relax test for GA

* Add latch mode to jsk_topic_tools/Relay (`#1675 <https://github.com/jsk-ros-pkg/jsk_common/issues/1675>`_)

* Add latch argument to advetiseImage and advertiseCamera (`#1673 <https://github.com/jsk-ros-pkg/jsk_common/issues/1673>`_)

  * Add new advertise method which expose latch parameter as an argument
  * Remove duplicated latch variable in advertiseCamera method
  * Add latch argument to advetiseImage and advertiseCamera
    * Add latch argument to advetiseImage and advertiseCamera instead of
    reading latch parameter from ros server in order to set different latch
    parameter for each publisher in one nodelet.

* Add passthrough_nodelet documentation (`#1657 <https://github.com/jsk-ros-pkg/jsk_common/issues/1657>`_)
* add parameters queue_size and slop (`#1658 <https://github.com/jsk-ros-pkg/jsk_common/issues/1658>`_)
* check nodelet version with NODELET_VERSION_MINIMUM (`#1665 <https://github.com/jsk-ros-pkg/jsk_common/issues/1665>`_)

  * return true for warnNoRemap if nodelet<1.9.11
  * add warnNoRemap function
  * remove version_gte for nodelet
  * just do not load nodelet getRemappings
  * add nodelet_version.h

* Contributors: Iori Yanokura, Kei Okada, Kentaro Wada, Koki Shinjo, Miyabi Tanemoto, Naoki Hiraoka, Naoya Yamaguchi, Ryohei Ueda, Shingo Kitagawa, Yuki Furuta

2.2.11 (2020-07-10)
-------------------
* [jsk_topic_tools] check nodelet version>=1.9.10 (`#1647 <https://github.com/jsk-ros-pkg/jsk_common/issues/1647>`_)
* [jsk_topic_tools/scripts/pose_stamped_publisher.py] fix orientation bug (`#1649 <https://github.com/jsk-ros-pkg/jsk_common/issues/1649>`_)
* Fix for noetic build (`#1648 <https://github.com/jsk-ros-pkg/jsk_common/issues/1648>`_)

  * fix for python3, except, print ....
  * fix print(), Exception as e for python3
  * fox for boost 1.67 (20.04)
  * migrate to noetic with ROS_PYTHON_VERSION=2/3, use multiple ROS distro strategy http://wiki.ros.org/noetic/Migration
  * upgrade package.xml to format=3

* call ros::param::get before set not to overwrite (`#1643 <https://github.com/jsk-ros-pkg/jsk_common/issues/1643>`_)

  * run test_standalone_complexed_nodelet.test
  * add test code for standalone_complexed_nodelet
  * call ros::param::get before set not to overwrite

* [jsk_topic_tools/SynchronizedThrottle] Reset sync policy in destructor (`#1640 <https://github.com/jsk-ros-pkg/jsk_common/issues/1640>`_)

* [jsk_topic_tools] import _pickle as pickle for python3 (`#1636 <https://github.com/jsk-ros-pkg/jsk_common/issues/1636>`_)

  * add comment in log_utils
  * import _pickle as pickle for python3, cpickle is no more used in python3

* add SoundRequest.volume for kinetic (`#1635 <https://github.com/jsk-ros-pkg/jsk_common/issues/1635>`_)
* Create tf.TransformListener before run timerf( `#1634 <https://github.com/jsk-ros-pkg/jsk_common/issues/1634>`_)

  * Assign listener varaible before run timer and the callback in order, not to lookup listener variable before it is assigned.

* [jsk_tools] Add --ping-trials option to roscore_regardless.pyf( `#1632 <https://github.com/jsk-ros-pkg/jsk_common/issues/1632>`_)

  * Sometimes ping is not stable. `--ping-trials` option enables roscore_regardless.py to verify host computer of rosmaster is alive by multi-times ping commands.

* [deprecated_relay] print warning message only when relayed topic is subscribed (`#1624 <https://github.com/jsk-ros-pkg/jsk_common/issues/1624>`_)

  * print warn only when the msg is subscribed
  * print warn only once in starting

* [jsk_tools] Add --timeout option to roscore_regardless.py (`#1622 <https://github.com/jsk-ros-pkg/jsk_common/issues/1622>`_)
* standalone_complexed_nodelet: add `params` key for each nodelet (`#1614 <https://github.com/jsk-ros-pkg/jsk_common/issues/1614>`_)

  * Add --timeout option to change timeout duration of ping command towards rosmaster computer.
  * --timeout option defaults to 10 seconds.

* jsk_nodelet: fix overwritting find_package(boost) (`#1618 <https://github.com/jsk-ros-pkg/jsk_common/issues/1618>`_)
* synchronized_throttle: add some more infos (`#1615 <https://github.com/jsk-ros-pkg/jsk_common/issues/1615>`_)
* stealth_relay_nodelet: fix error double free or corruption (fasttop) (`#1613 <https://github.com/jsk-ros-pkg/jsk_common/issues/1613>`_)

  * update standalone_complexed_nodelet sample launch
  * standalone_complexed_ndoelet: support params tag

* Contributors: Furushchev, Kei Okada, Ryo Koyama, Ryohei Ueda, Shingo Kitagawa, Yuki Furuta, Iory Yanokura

2.2.10 (2018-11-03)
-------------------

2.2.9 (2018-11-02)
------------------

2.2.8 (2018-11-01)
------------------
* Fix to install 'scripts' directory (`#1604 <https://github.com/jsk-ros-pkg/jsk_common/issues/1604>`_)
* Add reset to Timer in ConnectionBasedTransport (`#1597 <https://github.com/jsk-ros-pkg/jsk_common/issues/1597>`_)
  * Check if >=kinetic to pass reset arg to Timer

* Add test for data_collection_server (`#1599 <https://github.com/jsk-ros-pkg/jsk_common/issues/1599>`_)
  * Stop using cv2 in static_image_publisher.py
    To fix
    https://github.com/jsk-ros-pkg/jsk_common/pull/1599#issuecomment-417908500
  * Add reset to Timer in ConnectionBasedTransport
    To fix below:
    ```
  [ERROR] [1535796247.786932, 1535792085.063646]: [/get_heightmap] [sleep] ROS time moved backwards: 1.407559397s
  Exception in thread Thread-4:
  Traceback (most recent call last):
  File "/usr/lib/python2.7/threading.py", line 801, in __bootstrap_inner
  self.run()
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 226, in run
  r.sleep()
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 103, in sleep
  sleep(self._remaining(curr_time))
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 164, in sleep
  raise rospy.exceptions.ROSTimeMovedBackwardsException(time_jump)
  ROSTimeMovedBackwardsException: ROS time moved backwards
  Exception in thread Thread-4:
  Traceback (most recent call last):
  File "/usr/lib/python2.7/threading.py", line 801, in __bootstrap_inner
  self.run()
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 226, in run
  r.sleep()
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 103, in sleep
  sleep(self._remaining(curr_time))
  File "/opt/ros/kinetic/lib/python2.7/dist-packages/rospy/timer.py", line 164, in sleep
  raise rospy.exceptions.ROSTimeMovedBackwardsException(time_jump)
  ROSTimeMovedBackwardsException: ROS time moved backwards
  ^C[image_view-9] killing on exit
  [tile_image-8] killing on exit
  [get_heightmap/output/depth_view-7] killing on exit
  [get_heightmap-6] killing on exit
  [heightmap_frame_publisher-5] killing on exit
  [bbox_to_tf-4] killing on exit
  [bbox_array_to_bbox-3] killing on exit
  [rosbag_play-2] killing on exit
  [rosout-1] killing on exit
  [master] killing on exit
  shutting down processing monitor...
  ... shutting down processing monitor complete
  done
    ```
* [jsk_topic_tools] Fixed use_warn option (`#1592 <https://github.com/jsk-ros-pkg/jsk_common/issues/1592>`_)
* use PROJECT_NAME instad of __NODENAME_PREFIX (RANDOM) (`#1591 <https://github.com/jsk-ros-pkg/jsk_common/issues/1591>`_)
  * https://github.com/jsk-ros-pkg/jsk_common/pull/1586/files#r207146300
* jsk_topic_tools/cmake/nodelet.cmake: add random prefix before _single  (``#1586 <https://github.com/jsk-ros-pkg/jsk_common/issues/1586>`_)
* Contributors: Kei Okada, Kentaro Wada, Yohei Kakiuchi, Yuto Uchimi, Iori Yanokura

2.2.7 (2018-06-27)
------------------
* Add warnNoRemap to ConnectionBasedNodelet (`#1538 <https://github.com/jsk-ros-pkg/jsk_common/issues/1538>`_)
  * add version_gte 1.9.11 for nodelet
* jsk_topic_tools: add option to display diagnostic messages on warning level (`#1585 <https://github.com/jsk-ros-pkg/jsk_common/issues/1585>`_)
  * jsk_topic_tools: add option to set diangostic level
    jsk_topic_tools: update doc for jsk_topic_tools nodelet classes
* Add #include <boost/format.hpp> (`#1584 <https://github.com/jsk-ros-pkg/jsk_common/issues/1584>`_)
* jsk_topic_tools: add synchronized_throttle (`#1579 <https://github.com/jsk-ros-pkg/jsk_common/issues/1579>`_)
  * jsk_topic_tools: add synchronized_throttle
  * Add warnNoRemap to ConnectionBasedNodelet
* Fix roscore regardless (`#1576 <https://github.com/jsk-ros-pkg/jsk_common/issues/1576>`_)
  * jsk_topic_tools: fix isMasterAlive to work
* Contributors: Yuki Furuta, Kentaro Wada, Laurenz

2.2.6 (2018-01-05)
------------------
* jsk_topic_tools: stealth_relay_nodelet: support MessageEvent (`#1572 <https://github.com/jsk-ros-pkg/jsk_common/issues/1572>`_)
* jsk_topic_tools: stealth_relay add options as dynamic_reconfigure (`#1568 <https://github.com/jsk-ros-pkg/jsk_common/issues/1568>`_)
  * jsk_topic_tools: test_stealth_relay: disable updating dynamic reconfigure
  * jsk_topic_tools: test_stealth_relay: update timeout
  * jsk_topic_tools: stealth_relay: add deprecation warning
  * jsk_topic_tools: add options as dynamic_reconfigure

* jsk_topic_tools: connection_based_nodelet: fix typo in advertiseCamera (`#1558 <https://github.com/jsk-ros-pkg/jsk_common/issues/1558>`_)
* jsk_topic_tools: add stealth_relay for silently subscribing topic (`#1544 <https://github.com/jsk-ros-pkg/jsk_common/issues/1544>`_)
* Validate implementation of child class of ConnectionBasedTransport (`#1556 <https://github.com/jsk-ros-pkg/jsk_common/issues/1556>`_)
  * Check if publishers exist to avoid implementation failures
  * Use ABCMeta to avoid unexpected usage of ConnectionBasedTransport
    Someone use this class without any subscriptions,
    and in that case this class should not be used in general.
* Contributors: Kei Okada, Kentaro Wada, Yuki Furuta

2.2.5 (2017-06-19)
------------------

2.2.4 (2017-06-14)
------------------
* [jsk_topic_tools][LightweightThrottle] dynamic change update_rate (`#1514 <https://github.com/jsk-ros-pkg/jsk_common/pull/1514>`_)
  *  [jsk_topic_tools][lightweight_throttle] support jump back in time

* [jsk_topic_tools][connection_based_nodelet] add isSubscribed method (`#1523 <https://github.com/jsk-ros-pkg/jsk_common/pull/1523>`_)
* Test disconnection in test_connection.py (`#1520 <https://github.com/jsk-ros-pkg/jsk_common/pull/1520>`_)
  - modified:   test/test_connection.py
  - https://github.com/jsk-ros-pkg/jsk_common/pull/1520#issuecomment-298151270
* [jsk_topic_tools][connection_based_nodelet] warn if onInitPostProcess is not called (`#1513 <https://github.com/jsk-ros-pkg/jsk_common/pull/1513>`_)
* Contributors: Kentaro Wada, Yuki Furuta

2.2.3 (2017-03-23)
------------------
* jsk_topic_tools/scripts/tf_to_transform.py: Use different value for duration and rate in tf_to_transform.py (`#1509 <https://github.com/jsk-ros-pkg/jsk_common/issues/1509>`_)
  * Rate can be 50 - 100 for example, but duration should be ~1 [s] even
    so. In previous implementation, the duration will be 1/100 - 1/50 [s]
    and it is too small to resolve tf.
  * Fix for flake8
* Contributors: Kentaro Wada

2.2.2 (2016-12-30)
------------------

2.2.1 (2016-12-13)
------------------
* add tf_to_transform node (`#1482 <https://github.com/jsk-ros-pkg/jsk_common/issues/1482>`_)
* Contributors: Shingo Kitagawa

2.2.0 (2016-10-28)
------------------
* include/jsk_topic_tools/log_utils.h : JSK_ROS_XXX logging macros are not necessary just recently. Its feature is already covered by ROSCONSOLE_FORMAT environmental variable. http://wiki.ros.org/rosconsole#Console_Output_Formatting  (`#1461 <https://github.com/jsk-ros-pkg/jsk_common/issues/1461>`_)

  * Stop using deprecated jsk_topic_tools/log_utils.h (`#1470 <https://github.com/jsk-ros-pkg/jsk_common/issues/1470>`_)
    see
    - https://github.com/jsk-ros-pkg/jsk_common/pull/1462
    - https://github.com/jsk-ros-pkg/jsk_common/issues/1461
  * Fix too many warnings about JSK_ROS_XXX (`#1468 <https://github.com/jsk-ros-pkg/jsk_common/issues/1468>`_)
  * [jsk_topic_tools] Deprecate JSK log macros and show warning (`#1462 <https://github.com/jsk-ros-pkg/jsk_common/issues/1462>`_)
    * feedback: Use ROS_WARN
    * Deprecate JSK log macros and show warning
     See https://github.com/jsk-ros-pkg/jsk_common/issues/1461

* [jsk_topic_tools/scripts/tf_to_pose.py] add rate param. (`#1457 <https://github.com/jsk-ros-pkg/jsk_common/issues/1457>`_)

* Contributors: Kentaro Wada, Masaki Murooka

2.1.2 (2016-09-14)
------------------

2.1.1 (2016-09-07)
------------------
* Fix missing installation of jsk_topic_tools_test_nodelet.xml
* Contributors: Kentaro Wada

2.1.0 (2016-09-06)
------------------
* [synchronize_republish.py] Republish after approximate synchronization (`#1443 <https://github.com/jsk-ros-pkg/jsk_common/issues/1443>`_)

  * Add sample for synchronize_republish.py
  * Add script to publish statid image for sample/testing
  * Republish after approxiamte synchronization
  * Refactor synchrnoze_republish.py (making it pythonic)

* Refactor CMake files (`#1447 <https://github.com/jsk-ros-pkg/jsk_common/issues/1447>`_)

  * Use project exported library for linking target library
  * Add ::test namespace to avoid conflicts of nodelet class name
  * Rename to have log_utils in the filename
  * Nodelet should be have suffix of _nodelet

* add JSK_NODELET_LOG_THROTTLE (`#1446 <https://github.com/jsk-ros-pkg/jsk_common/issues/1446>`_)

  * [jsk_topic_tools] add test for JSK_NODELET_LOG
  * [jsk_topic_tools/src/log_utils.h] add THROTTLE to JSK_NODELET_LOG

* Contributors: Kei Okada, Kentaro Wada, Yuki Furuta

2.0.17 (2016-07-21)
-------------------
* Add JSK_ROS_XXX_THROTTLE, JSK_ROS_XXX_STREAM_THROTTLE
* Contributors: Kentaro Wada

2.0.16 (2016-06-19)
-------------------
* Fix unreasonable test name of test_log_utils.cpp
* Add test for getFunctionName
* Use JSK_NODELET_WARN in connection_based_nodelet
* Show only func name in JSK_XXX log utils
* Contributors: Kentaro Wada

2.0.15 (2016-06-13)
-------------------
* add parameter for selecting MultiThread callback or SingleThread callback
* Test LoggingThrottle
* Implement logXXX_throttle
* Support async in is_synchronized
* Install only usable *.test files
* Test and documentize tf_to_pose.py
* Transform tf to pose and publish it
* Contributors: Kentaro Wada, Yohei Kakiuchi

2.0.14 (2016-05-14)
-------------------
* Show node name and func name by log_utils
* Contributors: Kentaro Wada

2.0.13 (2016-04-29)
-------------------

2.0.12 (2016-04-18)
-------------------
* Set flag of subscribed even when always_subscribe
  Modified:
  - jsk_topic_tools/src/connection_based_nodelet.cpp
* Show test condition for 'scripts/is_synchronized'
* Support timeout and exit fastly
* Add method of wait_for_sync in 'scripts/is_synchronized'
* Set queue_size as 100
* Fix unregistering of the subscribers
* Exit with exit code to represent the synchronization
* Use rostime to check synchronization
* Contributors: Kentaro Wada

2.0.11 (2016-03-20)
-------------------
* [jsk_topic_tools] Set property is_initialized
  Modified:
  - jsk_topic_tools/src/jsk_topic_tools/transport.py
* Contributors: Kentaro Wada

2.0.10 (2016-02-13)
-------------------
* [jsk_topic_tools] Fix topic to advertise by advertiseImage and advertiseCamera
* Support jsk_tilt_laser and jsk_topic_tools on OS X
* [jsk_topic_tools] Find Boost with quiet option always in order
  to avoid link error with boost programs options.
* [jsk_topic_tools] Add script to synchronize timestamp of topics
  and republish them for visualization
* [jsk_topic_tools/scripts/bag2csv.py] support flatten option in bag2csv.
* [jsk_topic_tools] Return to avoid segfault when --inout opt
  Modified:
  - jsk_topic_tools/cmake/single_nodelet_exec.cpp.in
* [jsk_topic_tools] Add symlink to doc
* [jsk_topic_tools] Add tool to check synchronized topics
  Added:
  - jsk_topic_tools/scripts/is_synchronized.py
* [jsk_topic_tools] Stop using roslint as test
  Need https://github.com/jsk-ros-pkg/jsk_travis/pull/219
  Modified:
  jsk_topic_tools/CMakeLists.txt
* Update maintainer of jsk_network_tools and jsk_topic_tools
* Contributors: Kentaro Wada, Masaki Murooka, Ryohei Ueda

2.0.9 (2015-12-14)
------------------
* [jsk_topic_tools] Fix typo: test -> text in rosping_existence.py
* [jsk_topic_tools] Stop using enum34 and use just int
* [jsk_topic_tools/rosping_existence] Add ~speak_text parameter to customization
* [jsk_topic_tools/log_utils] Fix include guard.
  Define warnNoRemap in include guard section.
* [jsk_topic_tools] Find Boost_LIBRARIES once nodelet.cmake
* Contributors: Kentaro Wada, Ryohei Ueda

2.0.8 (2015-12-07)
------------------
* [jsk_topic_tools] Add roslint_cpp for src/log_utils.cpp
* [jsk_topic_tools] Add roslint_python
* [jsk_topic_tools] Refactor CMakeLists.txt by moving rostest find_package
* [jsk_topic_tools] Fix for pep8
* [jsk_topic_tools/ConnectionBasedNodelet] Support image_transport.
  Add advertiseImage and advertiseCamera.
  closes `#1198 <https://github.com/jsk-ros-pkg/jsk_common/issues/1198>`_
* Contributors: Kentaro Wada, Ryohei Ueda

2.0.7 (2015-12-05)
------------------
* Use ccache if installed to make it fast to generate obj file
* [jsk_topic_tools] Fix linking for boost_program_options
* [jsk_topic_tools] Add sample launch file for standalone_complexed_nodelet
* [jsk_topic_tools] Show input/output topics with --inout opt
* Contributors: Kentaro Wada, Ryohei Ueda

2.0.6 (2015-12-02)
------------------

2.0.5 (2015-11-30)
------------------
* [jsk_topic_tools] Rename _util.py -> _utils.py
* [jsk_topic_tools] Also fix import in test_name_util.py: name_util -> name_utils
* [jsk_topic_tools] Fix renamed module import in log_utils: name_util -> name_utils
* Contributors: Iori Kumagai, Kentaro Wada, Yuto Inagaki

2.0.4 (2015-11-25)
------------------
* [jsk_topic_tools] test related things in CATKIN_ENABLE_TESTING block
* [jsk_topic_tools] Test warnNoRemap  Closes `jsk-ros-pkg/jsk_recognition#1322 <https://github.com/jsk-ros-pkg/jsk_recognition/issues/1322>`_
* [jsk_topic_tools/rosping_existence] Speak dead nodes
* Use gcc -z defs to check undefined symbols in shared objects  Related to https://github.com/jsk-ros-pkg/jsk_recognition/pull/1330
* [jsk_topic_tools] Retry to 3 times
* [jsk_topic_tools] Test rosparam_utils.cpp with gtest
* [jsk_topic_tools] Test warn_no_remap
* [jsk_topic_tools] Test jsk_topic_tools.log_util
* [jsk_topic_tools] Test jsk_topic_tools.name_util
* [jsk_topic_tools] add_library src/log_utils.cpp
* build_depend -> test_depend roscpp_tutorials
* Reasonable connection num for connection_based_nodelet
* [jsk_topic_tools] Use retry for <test> tag
* Refactor test_hz_measure.py as good example
* Refactor test_connection.py as good example
* Refactor: test_block.py as good example
* [jsk_topic_tools] display input/output by --inout
* [jsk_topic_tools] Fix style (indent)
* [jsk_topic_tools] Follow name rule *_utils.py
* [jsk_topic_tools] warnNoRemap for cpp nodes
* Generate Documentation for jsk_topic_tools
* [jsk_topic_tools] Function to warn with no remappings
* [jsk_topic_tools] Correctly return instance
* [jsk_topic_tools] Retry test max to 3 times
* [jsk_topic_tools] add topic_statistics.py
* [jsk_topic_tools] Correctly unsubscribe with multiple publishers
* [jsk_topic_tools] ``add_rostest`` problem should be fixed in latest catkin For https://github.com/jsk-ros-pkg/jsk_common/pull/1178#issuecomment-147396447
* [jsk_topic_tools] Describe about ~always_subscribe in warning
* [jsk_topic_tools] Add ~always_subscribe param for ConnectionBasedTransport
* [jsk_topic_tools] Correctly set connection status
* [jsk_topic_tools] Add log_utils.py
* [jsk_topic_tools] Add python-enum34 as run_depend
* [jsk_topic_tools] List depends in alphabetical order
* [jsk_topic_tools] Test ConnectionBasedTransport
* [jsk_topic_tools] Test ConnectionBasedNodelet with rostest
* [jsk_topic_tools] Rename to test_connection_based_nodelet.test
* [jsk_topic_tools] Python ConnectionBasedTransport
* [jsk_topic_tools] Utility to publish PoseStamped with given static transformation
* [jsk_topic_tools/ConnectionBasedNodelet] Read `verbose_connection` as well as `~verbose_connection`
* [jsk_topic_tools/ConnectionBasedNodelet] `~verbose_connection` parameter to print verbose messages about connection
* [jsk_topic_tools] Ros error for rosparam type conversion
* [jsk_topic_tools] Warn when no connection in a few sec Closes `#1132 <https://github.com/jsk-ros-pkg/jsk_common/issues/1132>`_  The warning message should be write with ROS_INFO,  for no many warning when running with roslaunch.
* [jsk_topic_tools] Supress output messages from testing
* [jsk_topic_tools] Depends on roscpp and rostime explicitly
* [jsk_topic_tools] Faster implementation of test_topic_compare.py by removing magic sleep
* [jsk_topic_tools/ConnectionBasedNodelet] Add latch option to advertise template method
* [jsk_topic_tools/LightweightThrottle] Clean-up codes and added some comments
* [jsk_topic_tools] Add readme about standalone_complexed_nodelet
* [jsk_topic_tools] check /run_id param to know roscore is restarted or not
* [jsk_topic_tools/standalone_complexed_nodelet] Fix handling of reampping name resolvance
* [jsk_topic_tools] Add space after [functionname]
* Contributors: Yuki Furuta, Kei Okada, Kentaro Wada, Ryohei Ueda

2.0.3 (2015-07-24)
------------------
* [jsk_topic_tools] Install missing executables
* [jsk_topic_tools/standalone_complexed_nodelet] Support if and unless
  fields and read parameter from ~nodelet_%lu as well as ~nodelet
* [jsk_topic_tools] Introduce new nodelet manager called
  standalone_complexed_nodelet.
  It reads nodelet clients from rosparam and launch them. It is a general
  model for nodelet like stereo_image_proc. It does not need different
  processes for manager/clients
* [jsk_topic_tools] Make advertise template method critical section in
  order to avoid race condition between advertise and connectionCallback
* [jsk_topic_tools] Add StringRelay nodelet to test DiagnosticNodelet class
* Contributors: Ryohei Ueda

2.0.2 (2015-07-07)
------------------
* [jsk_topic_tools] add install config directory
* [jsk_topic_tools] Add number of subscribers to diagnostic information
* [jsk_topic_tools/Relay] Add more readable diagnostic including last time it receives input topic
* [jsk_topic_tools/Relay] Add diagnostic information
* [jsk_topic_tools] Update default diagnostic message to be more useful
* Contributors: Yuki Furuta, Ryohei Ueda

2.0.1 (2015-06-28)
------------------
* [jsk_topic_tools] Add DeprecatedRelay nodelet for deprecated topics
* Contributors: Ryohei Ueda

2.0.0 (2015-06-19)
------------------

1.0.72 (2015-06-07)
-------------------
* [jsk_topic_tools] Add global nodehandle
* Contributors: Kentaro Wada

1.0.71 (2015-05-17)
-------------------
* [jsk_topic_tools] Add ~always_subscribe parameter to ConnectionBasedNodelet
  and DiagnosticNodelet to always subscribe input topics
* Contributors: Ryohei Ueda

1.0.70 (2015-05-08)
-------------------
* [jsk_topic_tools/Passthrough] Add ~request service like Snapshot
* Contributors: Ryohei Ueda

1.0.69 (2015-05-05)
-------------------
* [jsk_topic_tools] Shorter test duration for topic_buffer/hztest_chatter_update
* Contributors: Ryohei Ueda

1.0.68 (2015-05-05)
-------------------
* [jsk_topic_tools] Add log_utils.h to print with __PRETY_FUNCTION__
* Contributors: Ryohei Ueda

1.0.67 (2015-05-03)
-------------------
* [jsk_topic_tools] Do not subscribe input if no need in Passthrough nodelet
* [jsk_topic_tools] Remove non-used TransportHint from relay_nodelet
* Contributors: Ryohei Ueda

1.0.66 (2015-04-03)
-------------------

1.0.65 (2015-04-02)
-------------------

1.0.64 (2015-03-29)
-------------------
* [jsk_topic_tools] Publish timestamp from snapshot as it publishes ~output
* [jsk_topic_tools] Add ~stop service to force to stop publishing messages
* Contributors: Ryohei Ueda

1.0.63 (2015-02-19)
-------------------
* [jsk_topic_tools] Add Passthrough nodelet to relay topics during
  specified duration
* Contributors: Ryohei Ueda

1.0.62 (2015-02-17)
-------------------
* [jsk_topic_tools] Add ~latch option to snapshot nodelet
* Contributors: Ryohei Ueda

1.0.61 (2015-02-11)
-------------------
* [jsk_topic_tools] Fix snapshot to publish first message correctly
* [jsk_topic_tools] Add service interface to change output topic of relay node
* anonymous node
* add flatten mode for array type message
* remove space after ,
* add argument exception handler
* add csv exporter for rosbag
* Contributors: Yuki Furuta, Ryohei Ueda

1.0.60 (2015-02-03)
-------------------
* [jsk_topic_tools] add std_srvs

1.0.59 (2015-02-03)
-------------------
* [jsk_topic_tools] Add document about nodelet utility classes
* [jsk_topic_tools] Fix license: WillowGarage -> JSK Lab
* [jsk_topic_tools] Add documentation about color_utils.h
* Remove rosbuild files
* [jsk_topic_tools] Return true in service callback of snapshot nodelet
* [jsk_topci_tools] Fix heatColor function to return std_msgs::ColorRGBA
* [jsk_topic_tools] Add new utility to take snapshot of topic
* Contributors: Ryohei Ueda

1.0.58 (2015-01-07)
-------------------
* [jsk_topic_tools] Indigo test seems to be broken,
  so skip testing on indigo
* [jsk_topic_tools] Do not implement updateDiagnostic
  as pure virtual method
* Reuse isMasterAlive function across scripts which
  want to check master state
* Contributors: Ryohei Ueda

1.0.57 (2014-12-23)
-------------------
* Add function to compute heat color gradient
* Add new script: static_transform_pose_stamped. It looks like tf's
  satatic_transform_publisher but it re-publishes geometry_msgs/PoseStamped.
* Contributors: Ryohei Ueda

1.0.56 (2014-12-17)
-------------------

1.0.55 (2014-12-09)
-------------------
* added topic_buffer_periodic_test.launch and added argument to topic_buffer_client/server_sample.launch
* add mutex lock in callback and thread function
* enable to select periodic mode from server param
* enable to select periodic mode from server param
* send request periodic publish from client when rosparam is set
* add update periodically function
* Contributors: Yuki Furuta, Masaki Murooka

1.0.54 (2014-11-15)
-------------------

1.0.53 (2014-11-01)
-------------------
* add nodelet to check vital of topic
* Contributors: Ryohei Ueda

1.0.52 (2014-10-23)
-------------------
* Move several utilities for roscpp from jsk_pcl_ros
* Contributors: Ryohei Ueda

1.0.51 (2014-10-20)
-------------------

1.0.50 (2014-10-20)
-------------------
* use 300 for default message_num, rostopic hz uses 50000? https://github.com/ros/ros_comm/blob/indigo-devel/tools/rostopic/src/rostopic/__init__.py#L111
* use median instead of average
* Contributors: Kei Okada

1.0.49 (2014-10-13)
-------------------
* Fix location of catkin_package of jsk_topic_tools
* Contributors: Ryohei Ueda

1.0.48 (2014-10-12)
-------------------

1.0.47 (2014-10-08)
-------------------
* Install executables build as single nodelet
* LightweightThrottle does not subscribe any topics if no need
* fix mutex lock of relay node
* Do not subscribe topics until mux/output is subscribed
* Contributors: Ryohei Ueda

1.0.46 (2014-10-03)
-------------------
* Do not use sleep inside of lightweight_throttle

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
* Compile transform_merger on catkin
* Use PLUGINLIB_EXPORT_CLASS instead of deprecated PLUGINLIB_DECLARE_CLASS
* Contributors: Ryohei Ueda

1.0.40 (2014-09-19)
-------------------
* Add diagnostic utils from jsk_pcl_ros
* Contributors: Ryohei Ueda

1.0.39 (2014-09-17)
-------------------

1.0.38 (2014-09-13)
-------------------
* add new utility function colorCategory20 to jsk_topic_tools
* Contributors: Ryohei Ueda

1.0.36 (2014-09-01)
-------------------
* Add rosparam_utils.cpp: utility functions for ros parameters
* Contributors: Ryohei Ueda

1.0.35 (2014-08-16)
-------------------
* add nodelet.cmake to export utility cmake macro to
  compile nodelet libraries
* Contributors: Ryohei Ueda

1.0.34 (2014-08-14)
-------------------
* add new class: VitalChecker from jsk_pcl_ros
* Contributors: Ryohei Ueda

1.0.33 (2014-07-28)
-------------------
* compile time_acucmulator.cpp on rosbuild environment
* add depend to dynamic_tf_reconfigure
* Contributors: Ryohei Ueda, Yuto Inagaki

1.0.32 (2014-07-26)
-------------------
* fix compilation for jsk_topic_tools::TimeAccumulator
* Contributors: Ryohei Ueda

1.0.31 (2014-07-23)
-------------------
* add class TimeAccumulator to measure and accumurate time to jsk_topic_tools
* Contributors: Ryohei Ueda

1.0.30 (2014-07-15)
-------------------
* add tool to check the existence of ros nodes and publish them to diagnostics
* Contributors: Ryohei Ueda

1.0.29 (2014-07-02)
-------------------

1.0.28 (2014-06-24)
-------------------
* initialize variable in relay_nodelet
* shutdown subscriber if no need to publish message in relay nodelet
* Merge pull request #466 from garaemon/add-single-executable-for-nodelet
  Add single executables for nodelets of jsk_topic_tools
* add single executable files for each nodelet in jsk_topic_tools
* add test code for block nodelet
* add nodelet to BLOCK topic pipeline according to the number of the subscribers
* add nodelet to relay topic
* Contributors: Ryohei Ueda, Yusuke Furuta

1.0.27 (2014-06-10)
-------------------
* add nodelet to relay topic
* Contributors: Ryohei Ueda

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
* add new nodelet: HzMeasure to measure message rate
* display info in debug mode
* print ignoring tf
* Merge remote-tracking branch 'tarukosu/ignore-specific-transform' into ignore-specific-transform
* add output='screen'
* use joint_states_pruned_buffered instead of _update
* remap /joint_states to /joint_states_pruned_update
* add ignoreing tf config
* add launch file for send joint state and other tf
* prune velocity and effort in joint state
* ignoring tf designated in yaml
* Contributors: Ryohei Ueda, Yusuke Furuta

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
* change the length of the name field according to the topic now the script subscribes
* print topic name rather than topic index and prettier format
* add test launch file for topic_compare and run it on catkin and rosbuild
* add test script and do not run load_manifest, it's not required
* add topic_compare.py
* Contributors: Ryohei Ueda, Yuki Furuta

1.0.9 (2014-04-12)
------------------
* use ShapeShifter rather than ShapeShifterEvent
* fix for goovy SEGV
  * use ros::Subscriber's pointer
  * use topic_tools::ShapeShiter rather than ShapeShifterEvent
  * not call getPrivateNodeHandle so many times
* Contributors: Ryohei Ueda

1.0.8 (2014-04-11)
------------------

1.0.7 (2014-04-10)
------------------
* add documentation on nodelet xml
* Contributors: Ryohei Ueda

1.0.6 (2014-04-07)
------------------
* add a sample for mux nodelet and does not use mux nodehandle.
  not using mux NodeHandle is different from original mux in topic_tools.
  now private nodehandle, which is the name of nodelet instance,
  behaves as 'mux' name of mux/topic_tools.
  If you want to use mux_** tools, you just specify nodelet name as mux name.
* implement nodelet version of mux with the same api to topic_tools and no need to specify the
  message type as well as topic_tools/mux
* add rostopic dependency to run test for LightweightThrottle
* update documentation of nodelet xml
* add test code for LightwehgitThrottle
* add a sample launch file for LightwehgitThrottle
* publish data only if any subscriber is
* compile nodelet on rosbuild too
* fixing dependency for nodelet usage
  depends to nodelet on manifest.xml, package.xml and catkin.cmake
* add xml declaration for nodlet plugin
* read update_rate from the parameter ~update_rate
* implement lightweight nodelet throttle
* add lightweight nodelet throttle skelton cpp/header file
* change arg name and node name
* Contributors: Ryohei Ueda, Yusuke Furuta

1.0.4 (2014-03-27)
------------------
* move the location of generate_messages and catkin_package to avoid emtpy
  catkin variables problem caused by roseus. it's a hack.
* Contributors: Ryohei Ueda

1.0.3 (2014-03-19)
------------------

1.0.2 (2014-03-12)
------------------
* `#299 <https://github.com/jsk-ros-pkg/jsk_common/issues/299>`_: fix typo: dependp -> depend
* `#299 <https://github.com/jsk-ros-pkg/jsk_common/issues/299>`_: add depend tag to jsk_topic_tools/manifest.xml because of previous breaking change of manifest.xml
* `#299 <https://github.com/jsk-ros-pkg/jsk_common/issues/299>`_: replace .test suffix with .launch in jsk_topic_tools' rosbuild cmake
* `#299 <https://github.com/jsk-ros-pkg/jsk_common/issues/299>`_: add full path to rostest of ros_topic_tools
* Contributors: Ryohei Ueda

1.0.1 (2014-03-07)
------------------
* set all package to 1.0.0
* Contributors: Kei Okada

1.0.0 (2014-03-05)
------------------
* set all package to 1.0.0
* fix typo CATKIN-DEPEND -> CATKIN_DEPEND
* add install to catkin.cmake
* (kill_server_and_check_close_wait.py) num=1 is ok for test_close_wait_check?
* add rostest and roscpp_tutorials
* use rosdep instead of depend
* add rostest
* add description in topic buffer sample program
* add buffer client and server for tf
* merge transform message to publish at low rate
* add sample launch files for specific transform
* do not initialize pub_update in use_service mode and restart serviceClient if sc_update.call failed, fixed Issue `#266 <https://github.com/jsk-ros-pkg/jsk_common/issues/266>`_
* rename to test_topic_buffer_close_wait.launch and add kill_server_and_check_close_wait.py
* add test launch for CLOSE_WAIT problem
* fixing output of ROS_INFO
* supporting topicized /update and parameterized /list
* fix test code chatter_update only publish every 10 min
* update topic_buffer_server/cliet, client automatically calls /update service to get latest information on server side ,see Issue `#260 <https://github.com/jsk-ros-pkg/jsk_common/issues/260>`_
* support update_rate param to configure how often client calls /update, see issue `#260 <https://github.com/jsk-ros-pkg/jsk_common/issues/260>`_
* client to call update to get current information on publish rate
* add rosbuild_add_rostest
* fix output message
* fix problem reported on `#260 <https://github.com/jsk-ros-pkg/jsk_common/issues/260>`_, add test code
* add more verbose message
* add sample launch file using topic_buffer
* update for treating multiple tf
* wait until service is available
* add specific transform publisher and subscriber
* add fixed_rate and latched parameter
* make catkin to work jsk_topic_tools
* add update service in topic_buffer_server
* fix xml: catkinize jsk_topic_tools
* fix broken xml: catkinize jsk_topic_tools
* fix broken xml: catkinize jsk_topic_tools
* catkinize jsk_topic_tools
* add jsk_topic_tools
* Contributors: Ryohei Ueda, Kei Okada, youhei, Yusuke Furuta
