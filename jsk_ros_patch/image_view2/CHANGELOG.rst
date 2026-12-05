^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package image_view2
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.6 (2026-12-06)
------------------
* Merge pull request #1847 from k-okada/image-view2-ros2-sample
  image_view2: add a ROS 2 sample
* image_view2: run the sample launch test in a namespace of its own
  So that it does not receive the 320x240 images of the rectangle launch
  test when the two run at the same time in one ROS domain.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: README: how to run the ROS 2 sample
  The README said there are no launch files on ROS 2. It now shows
  `ros2 launch image_view2 sample_image_view2.launch.xml` in the ROS 1 /
  ROS 2 section and the Sample section, what the sample publishes, its
  arguments, how to add one's own ImageMarker2 with `ros2 topic pub`, and
  where the sample image comes from and its license.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: test the ROS 2 sample with launch_testing
  sample_image_view2.launch.xml is run with gui:=false and the test checks
  that /camera/image/marked is published at the size of the sample image
  with the green shelf outline of publish_sample_image.py drawn on it, so
  that the sample, the ImageMarker2 subscription and the marker drawing of
  image_view2 on ROS 2 are kept working. It needs no display.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: add a ROS 2 sample, sample_image_view2.launch.xml
  On ROS 2 image_view2 had no launch file to try it: one had to start an
  image publisher and image_view2 by hand, and nothing published
  ImageMarker2, so the drawing of image_view2 was not seen.
  ros2 launch image_view2 sample_image_view2.launch.xml
  runs sample/publish_sample_image.py, which publishes
  sample/kiva_pod_image_color.jpg on /camera/image (with a pinhole
  /camera/camera_info) and 2D ImageMarker2s (line strip, polygon, points,
  text and a moving circle) on /image_marker, and image_view2 showing it
  in a window (gui:=false for none) and publishing /camera/image/marked.
  publish_sample_image.py is ROS 2 only (the ROS 1 samples use
  publish_lena.py): rclpy sets the byte constants of ImageMarker2 as
  bytes, so they are converted to int for the int32 type/action fields.
  The markers that do not change are sent once a second, not on every
  image, since image_view2 redraws and publishes marked on every marker.
  Only the ROS 2 install is added in CMakeLists.txt; the ROS 1 \*.launch in
  sample/ are not installed on ROS 2. ros2 launch finds the launch file in
  share/image_view2/sample, so it is not copied to launch/.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: add a small sample image of a shelf
  image_view2 has no image to try it on ROS 2: the ROS 1 sample uses
  scipy's ascent() (gone from scipy.misc in recent scipy), and
  jsk_rqt_plugins' kiva_pod_image_color.jpg, used by its ImageView2Plugin
  sample, is not installed on ROS 2. This is that image, resized from
  1920x1080 to 640x360 (67 KB), so that a sample of image_view2 (and the
  rqt plugin) can use it from image_view2's share directory.
  The image is jsk_visualization/jsk_rqt_plugins/sample/kiva_pod_image_color.jpg
  (added by Yuto Uchimi in jsk-ros-pkg/jsk_visualization@ad89ecc, a photo of
  the JSK lab), distributed under the same BSD license as jsk-ros-pkg.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Merge pull request #1845 from k-okada/image-view2-rolling-node-interfaces
  image_view2 for rolling, and the ROS 2 CI on jazzy, kilted, lyrical and rolling
* image_view2: release ROS1_ROS2_COMPAT::g_node with the view, not to crash at shutdown
  The constructor sets the global ROS1_ROS2_COMPAT::g_node (for ROS_INFO()
  and ros::param::param() of jsk_ros1_ros2_compat) to the node, so the node
  outlived main() and was destroyed by the exit handlers, after the global
  objects of the middleware. Destroying its services there crashed in
  DomainParticipantImpl::unregister_type() of Fast DDS (SIGSEGV, or SIGABRT),
  on every distribution, and test_rectangle_mouse_event_launch_test.py
  failed with exit code -11. Reset g_node in the destructor of ImageView2 so
  that the node is destroyed at the end of main().
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: the node, not its pointer, for image_transport and tf2_ros of rolling
  The binary job of rolling on Ubuntu 26.04 failed to compile image_view2.cpp: image_transport
  and tf2_ros of rolling take the node interfaces of the node (rclcpp::node_interfaces::
  NodeInterfaces), and not rclcpp::Node::SharedPtr or rclcpp::Node \*:
  error: cannot bind non-const lvalue reference of type 'rclcpp::Node\*&' to an rvalue ...
  error: 'class std::shared_ptr<rclcpp::Node>' has no member named 'get_node_base_interface'
  With image_transport/node_interfaces.hpp of the new API, ImageTransport, TransportHints and
  TransformListener take \*node, as opencv_apps does; jazzy and kilted keep the pointer. Built in
  ros:rolling-ros-base (resolute) and on jazzy.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Merge pull request #1844 from k-okada/readme-update
* image_view2: marked of ROS 2 under the image topic, as image/marked of ROS 1
  On ROS 2, local_it was the image transport of the node, as ROS 2 image_transport has no
  ImageTransport of a namespace (local_it(camera) of ROS 1), so marked was published in the
  namespace of the node (e.g. /marked), not as image/marked of ROS 1 (ce1d34f documented it).
  It is advertised by its full name under the image topic, and the README is back to
  image/marked; rectangle_mouse_event_launch_test checks /camera/image/marked (it fails
  without the change). The exit code -11 of image_view2 at the end of the test is of the code
  before too.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2/README.md: marked of ROS 2 is in the namespace of the node
  On ROS 2, local_it of image_view2.cpp is the image transport of the node, so marked is
  published in the namespace of the node (e.g. /marked), not under the image topic as
  image/marked of ROS 1. Pointed out by the review of Copilot.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* image_view2: README of the nodes, their ROS 1 / ROS 2 support and the usage
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.5 (2026-11-10)
------------------
* Merge pull request #1841 from k-okada/rosdistro-55117-review
  rosdistro#55117 review: add LICENSE to each package, use SPDX license identifiers
* Merge pull request #1840 from k-okada/rhel-ambiguous-shebang
  Fix RHEL rpm build (ambiguous python shebang) of image_view2 and uv venv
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
* image_view2: do not install ROS1 test scripts on ROS2 (RHEL ambiguous shebang)
  test/publish\_*.py have a "#!/usr/bin/env python" shebang and are installed
  executable, which makes brp-mangle-shebangs fail the RHEL rpm build.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.4 (2026-11-04)
------------------
* Merge pull request `#1838 <https://github.com/jsk-ros-pkg/jsk_common/issues/1838>`_ from k-okada/no-ament-target-dependencies
  Fix ROS2 buildfarm binary jobs of 3.0.3: lyrical (ament_target_dependencies, message_filters), jsk_rosbag_tools samples/
* [image_view2, audio_video_recorder] build on lyrical: no ament_target_dependencies, message_filters \*.hpp
  The lyrical binary jobs fail with "Unknown CMake command
  ament_target_dependencies": ament_cmake 2.8 (lyrical) dropped it. Link
  the exported targets with target_link_libraries() instead;
  pcl_conversions (before lyrical) and jsk_ros1_ros2_compat export include
  directories only, so add their \*_INCLUDE_DIRS.
  lyrical's message_filters also has \*.hpp headers only, so
  audio_video_recorder includes those on ROS2 (jazzy has both).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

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

3.0.0 (2026-10-29)
------------------
* Merge pull request `#1826 <https://github.com/jsk-ros-pkg/jsk_common/issues/1826>`_ from k-okada/ros2-support
  Add ROS2 support to jsk_ros1_ros2_compat, dynamic_tf_publisher, jsk_topic_tools, jsk_tools, audio_video_recorder, jsk_data, image_view2, jsk_rosbag_tools
* [image_view2] add ROS2 support
* [image_view2] migrate tf lookups from tf to tf2_ros/geometry_msgs
  lookupTransformation() and the draw*3D methods (drawFrames,
  drawLineStrip3D, drawLineList3D, drawPolygon3D, drawPoints3D,
  drawText3D, drawCircle3D) used tf::TransformListener/tf::StampedTransform/
  tf::Stamped<tf::Point>, all tf1-only types with no ROS2 port.
  Switch to tf2_ros::Buffer/TransformListener and geometry_msgs::
  TransformStamped/PointStamped/PoseStamped, transforming points via
  tf2::doTransform() instead of tf1's transformPoint(). Several call
  sites also reuse the single `transform` already looked up by
  lookupTransformation() (via tf2::doTransform) instead of independently
  re-deriving it per axis/point, as tf1's transformPoint() did.
  Preparation for ROS2 support (tf2_ros/geometry_msgs are what ROS2
  provides; tf1 is ROS1-only), with no behavior change under ROS1.
* [image_view2] templatize publish helper methods (no functional change)
  publishMonoImage()/publishRectFromMaskImage() take a ros::Publisher&
  today; ROS2's per-message-type rclcpp::Publisher<T>::SharedPtr means
  they will need to work with more than one concrete publisher type, so
  templatize them on the publisher type (PubT) now, in preparation for
  ROS2 support.
  Template definitions must be visible at their instantiation sites, so
  they move from image_view2.cpp into image_view2.h, right after the
  class. No behavior change under ROS1: PubT is always ros::Publisher
  here, so pub.publish(...) is exactly as before.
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
* Contributors: Kei Okada

2.2.16 (2025-01-06)
-------------------

2.2.15 (2024-12-13)
-------------------

2.2.14 (2024-12-12)
-------------------

2.2.13 (2023-11-09)
-------------------
* Fix for Noetic (`#1774 <https://github.com/jsk-ros-pkg/jsk_common/issues/1774>`_)

  * test/publish_mouse_event.py: value of MouseEvent  must be integer

* add test to compile on 22.04, see `#1770 <https://github.com/jsk-ros-pkg/jsk_common/issues/1770>`_ (`#1773 <https://github.com/jsk-ros-pkg/jsk_common/issues/1773>`_)

  * revert code before C++11
  * avoid boost::bind (esp. global _1)
    it's deprecated to use global _1 from boost for a while now
    and the Debian ROS packages do not provide it anymore.
  * do not specify c++ standard
    it break with current log4cxx which requires c++17.
    No, going forward it's no option to specify the standard anymore.
    And it's not necessary either.

* Fixed typo of Software License Agreement. and/o2r to and/or (`#1764 <https://github.com/jsk-ros-pkg/jsk_common/issues/1764>`_)

* Contributors: Kei Okada, Shingo Kitagawa, Iory Yanokura, v4hn

2.2.12 (2022-06-07)
-------------------
* set ccache prefix only for cmake <= 3.4 (`#1694 <https://github.com/jsk-ros-pkg/jsk_common/issues/1694>`_)
* Contributors: Yuki Furuta

2.2.11 (2020-07-10)
-------------------
* fix for noetic build (`#1648 <https://github.com/jsk-ros-pkg/jsk_common/issues/1648>`_)

  * fox for opencv4
  * remove signals from find_package(Boost COMPONENTS ...)
  * migrate to noetic with ROS_PYTHON_VERSION=2/3, use multiple ROS distro strategy http://wiki.ros.org/noetic/Migration
  * upgrade package.xml to format=3

* Add sample code for image_view2f( `#1646 <https://github.com/jsk-ros-pkg/jsk_common/issues/1646>`_)

* Contributors: Kei Okada, Naoya Yamaguchi, Shingo Kitagawa

2.2.10 (2018-11-03)
-------------------

2.2.9 (2018-11-02)
------------------

2.2.8 (2018-11-01)
------------------
* Add comment about installation (`#1604 <https://github.com/jsk-ros-pkg/jsk_common/issues/1604>`_)
* [image_view2/image_view2.cpp] Correct grammer. 'could not found' -> could not find' (`#1606 <https://github.com/jsk-ros-pkg/jsk_common/issues/1606>`_)
* Contributors: Yuto Uchimi, Iori Yanokura

2.2.7 (2018-06-27)
------------------

2.2.6 (2018-01-05)
------------------
* image_view2: support kinetic (`#1573 <https://github.com/jsk-ros-pkg/jsk_common/issues/1573>`_)
* image_view2: fix publish_mouse_event (`#1564 <https://github.com/jsk-ros-pkg/jsk_common/issues/1564>`_)
* need to find pcl_ros for image_view2 (`#1541 <https://github.com/jsk-ros-pkg/jsk_common/issues/1541>`_)
* Contributors: Eisoku Kuroiwa, Kei Okada, Yuki Furuta

2.2.5 (2017-06-19)
------------------

2.2.4 (2017-06-14)
------------------

2.2.3 (2017-03-23)
------------------

2.2.2 (2016-12-30)
------------------
* test/publish_lena.py: lena() is not included in scipy from 0.17
* src/image_view2.cpp: add cv::waitKey for opencv3 installed from source to fix freezing issue
* Contributors: Kei Okada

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
* fix for error when using opencv3
* Contributors: Krishneel Chaudhary

2.0.13 (2016-04-29)
-------------------
* Support OpenCV3
* Contributors: Kentaro Wada

2.0.12 (2016-04-18)
-------------------

2.0.11 (2016-03-20)
-------------------
* Fix header of screenrectangle topic to include frame_id
  Modified:
  - jsk_ros_patch/image_view2/image_view2.cpp
* remove dynamic_reconfigure.parameter_generator, which only used for rosbuild
* [image_view2] Keep publishing test data
* Contributors: Kei Okada, Kentaro Wada, Ryohei Ueda

2.0.10 (2016-02-13)
-------------------
* [image_view2] retry 3 to avoid 'failed to launch' error
* Contributors: Kentaro Wada

2.0.9 (2015-12-14)
------------------
* [image_view2] Not test on hydro (jsk_tools/test_topic_published.py does not work on travis/jenkins)
  Modified:
  jsk_ros_patch/image_view2/CMakeLists.txt
* [image_view2] Use ccache if installed to make it fast to generate object files
* [image_view2] Install test dir for rostest after installed
  Modified:
  jsk_ros_patch/image_view2/CMakeLists.txt
* [image_view2] Refactor package.xml (sort and remove no need)
  Modified:
  jsk_ros_patch/image_view2/package.xml
* [image_view2] Test screenrectangle image with mouse event
  Closes https://github.com/jsk-ros-pkg/jsk_common/issues/1247
  Modified:
  jsk_ros_patch/image_view2/package.xml
  Added:
  jsk_ros_patch/image_view2/test/publish_lena.py
  jsk_ros_patch/image_view2/test/publish_mouse_event.py
  jsk_ros_patch/image_view2/test/rectangle_mouse_event.test
* [image_view2] avoid segfo caused by minus width for rectangle
* Contributors: Kentaro Wada, Ryohei Ueda, Yu Ohara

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
* [image_view2] Visualize depth image
* [image_view2] Describe about msg types with topics
* [image_view2] Describe about some publising topics
* [image_view2] Publish cropped image with roi Currently this is only work with rectangle mode.
* [image_view2] Describe ~interactive_mode actual value
* [image_view2] Add document about grabcut rect interaction
* [image_view2] Add document about grabcut interaction
* [image_view2] Add document about poly interaction
* [image_view2] Add document about line interaction
* [image_view2] Add documentation about rectangle mode interaction
* [image_view2] Add document about subscribing topics and advertising services
* [image_view2] Fix typo in document: ImageMarker -> ImageMarker2
* [image_view2] Add README.md
* Contributors: Kei Okada, Kentaro Wada, Ryohei Ueda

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
* [image_view2] Fix drawing of rectangle when interaction_mode is grabcut_rect
* Contributors: Ryohei Ueda

1.0.71 (2015-05-17)
-------------------

1.0.70 (2015-05-08)
-------------------

1.0.69 (2015-05-05)
-------------------
* [CMakeLists.txt] add depends to gen_cfg
* Contributors: Kei Okada

1.0.68 (2015-05-05)
-------------------

1.0.67 (2015-05-03)
-------------------
* [image_view2] add Fisheye Grid Line option
* [jsk_perception] add dynamic reconf for image_view2
* [image_view2] add grid option
* Contributors: Yuto Inagaki

1.0.66 (2015-04-03)
-------------------

1.0.65 (2015-04-02)
-------------------
* [image_view2] Use loner queue for event callback in order not to miss event topics
* Contributors: Ryohei Ueda

1.0.64 (2015-03-29)
-------------------
* [image_view2] Clear poly mode caches when image_view2 is resetted
* [image_view2] Support poly mode to select polygonal region on image
* [image_view2] Check if input image is valid and skip if the input is invalid
* [image_view2] Do not show warning message when scale is 0
* Contributors: Ryohei Ueda

1.0.63 (2015-02-19)
-------------------
* [image_view2] Publish marked image in local namespace
* [image_view2] Ignore scale=0 data in scale_interaction.py
* Contributors: Ryohei Ueda

1.0.62 (2015-02-17)
-------------------
* [image_view2] Add utility script to scale mouse event from image_view2
  for resized image
* [image_view2] Initialize window_selection_ and font_ variable even in
  no-window mode
* [image_view2] Publish rectangular region infromation even in grabcut_rect mode
* [image_view2] Reset rectangle region when changing mode
* [image_view2] Add none mode to ignore any interaction with the user
* [image_view2] Add new flag: ratio_scale to pecify size of text by ratio
  to the size of image
* [image_view2] Add left_up_origin flag to ImageMarker2 to draw text from left up origin
* Contributors: Ryohei Ueda

1.0.61 (2015-02-11)
-------------------
* [image_view2] Add topic interface to emulate mouse event
* [image_view2] Separate main function to another cpp file
* [image_view2] Add std_srvs/Empty interface to change interaction mode
* Contributors: Ryohei Ueda

1.0.60 (2015-02-03)
-------------------

1.0.59 (2015-02-03)
-------------------
* Remove rosbuild files
* [image_view2] Add service to change interaction mode
* [image_view2] Support continuous publishing in line selection mode
* [image_view2] Fix timing to publish points selected in line mode
* [image_view2] Add new interaction mode to select line
* [image_view2] Do not publish region outside of the image
* [image_view2] Add ~region_continuous_publish parameter and if it's true,
  image_view2 will keep publishing region selected by user
* [image_view2] Do not show image if no image is available
* [image_view2] Do not use time difference to detect point or rectangle
* Contributors: Ryohei Ueda

1.0.58 (2015-01-07)
-------------------
* [image_view2] Call GUI functions from main thread
* [image_view2] Add new interaction mode to image_view 2 to select
  foreground and background by rectangular region
* [image_view2] add mode to select foreground and background
  for grabcut
* [image_view2] Use opencv2 c++ function to handle window
* [image_view2] add utility function to resolve tf
* [image_view2] refactor to se smaller function
* [image_view2] Use parameter to change mode to select rectangle or
  freeform trajectory instad of "SHIFT KEY"
* [image_view2] Use camel case for methods and functions
* [image_view2] Separate header and cpp file for maintainance
* [image_view2] fix variable name with _ suffix and untabify indents
* [image_view2] Optimize image_view2 to decrease CPU load.
  1) add ~skip_draw_rate to throttle redrawing.
  2) use ros::spin if possible
* Redraw image even though no new message is available
* Add tab-width to image_view2.cpp
* Contributors: Ryohei Ueda

1.0.57 (2014-12-23)
-------------------

1.0.56 (2014-12-17)
-------------------

1.0.55 (2014-12-09)
-------------------

1.0.54 (2014-11-15)
-------------------

1.0.53 (2014-11-01)
-------------------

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
* remove depends to opencv2, since indigo depends on libopencv-dev, so we depends on cv_bridge whcih both hydro/indigo depends on it
* Contributors: Kei Okada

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
* publish the mouse position to movepoint topic during mouse move event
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

1.0.21 (2014-05-20)
-------------------
* does not check 0.5sec test if the image_view2 is in series mode.
* not use ros::Rate's sleep, use cvWaitKey to captuere
  keys to be pressed
* Contributors: Ryohei Ueda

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
* image_View2:add message_generation, message_runtime to package.xml
* in order to avoid empty catkin_LIBRARIES problem, call generate_messaegs after target_link_libraries
* fix typo CATKIN-DEPENDS -> CATKIN_DEPENDS
* Contributors: Ryohei Ueda, Kei Okada

1.0.2 (2014-03-12)
------------------
* `#299 <https://github.com/jsk-ros-pkg/jsk_common/issues/299>`_: add dependency image_view2 to image_view
* fix image_view2 dependency for rosbuild environment
* Contributors: Ryohei Ueda, nozawa

1.0.1 (2014-03-07)
------------------
* added CIRCLE3D type marker sample
* add CIRCLE3D type marker
* Contributors: Kei Okada, HiroyukiMikita

1.0.0 (2014-03-05)
------------------
* set all package to 1.0.0
* install image_view2
* use rosdep instead of depend package
* add find_package PCL for catkin
* supporting series selection in addition to rectangle selection
* use image_transport parameter, it is the same as image_view
* change for updating drawing while not image comming
* adding dependency to generation_message
* add show_info parameter to display curret frame rate, see Issue 247
* catkinize image_view2
* fix all the indent and add the function to fill in the polygon
* add function to draw in the circle
* new parameter: tf_timeout
* support to set the width of a line
* add ~resize_scale_x, ~resize_scale_y parameters for using resized image
* add subscribing point click
* add points_rectangle_extractor.cpp
* changed text msg visualizationo, bigger textsize and color
* add 3d strip/list/polygon/points/text  `#850 <https://github.com/jsk-ros-pkg/jsk_common/issues/850>`_
* fix typo
* add use_window param
* fix for fuerte
* fix deprecated functions
* update comment for TEXT
* use scale for size of the font
* add text example
* fix putText
* check lastCommonTime
* add comments
* added a flag for action==REMOVE&&id==-1, for clear all the markers
* namespace std is needed in image_view2.cpp
* add blurry mode
* set points size to 10
* fix out_msg.encoding from TYPE_32FC1 to bgr8
* update deprecated funcitons to current function api for cam_model
* change fond and use ROS_DEBUG to display tf exception
* send TF exception error at fist 5 times
* changed debug messages for markers from ROS_INFO to ROS_DEBUG
* update to new roseus msg format
* remove deprecated codes
* update to support bayer image and move to cv2
* draw selecting rectangle every time
* add TEXT type marker, only simple outputs yet
* enable ADD/REMOVE action, lifetime, marker colors partially
* change marker_sub buffer from 1 to 10
* remove /reset_time
* publish screenpoint and screenrectangle on namespace + imagetopic_name
* add example to see gripper_tool_frame in image_view2
* remove unused function cmvision-cb
* back to previous version, which is not using subscribeCamera, becouse of slow connection of pr2-network
* rewrite using subscribeCamera
* add image_view2/
* Contributors: Manabu Saito, kazuto, Kei Okada, youhei, Xiangyu Chen, Ryohei Ueda, mikita
