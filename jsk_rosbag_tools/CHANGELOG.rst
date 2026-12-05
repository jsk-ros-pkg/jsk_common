^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package jsk_rosbag_tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.6 (2026-12-06)
------------------
* Merge pull request #1845 from k-okada/image-view2-rolling-node-interfaces
  image_view2 for rolling, and the ROS 2 CI on jazzy, kilted, lyrical and rolling
* jsk_rosbag_tools: ndarray.tobytes() for the compressed images, as numpy >= 2.3 has no tostring()
  compress_img_msg()/compress_depth_msg() of cv.py called
  ndarray.tostring(), which was removed in numpy 2.3 (lyrical and rolling),
  so test_jsk_rosbag_tools_ros2.py::test_compress failed with
  AttributeError. Use tobytes(), falling back to tostring() on numpy < 1.9
  (indigo) which has no tobytes(), as jsk_topic_tools/array_to_heatmap.py
  does.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Merge pull request #1844 from k-okada/readme-update
* jsk_rosbag_tools: README of the nodes, their ROS 1 / ROS 2 support and the usage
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
* Merge pull request `#1838 <https://github.com/jsk-ros-pkg/jsk_common/issues/1838>`_ from k-okada/no-ament-target-dependencies
  Fix ROS2 buildfarm binary jobs of 3.0.3: lyrical (ament_target_dependencies, message_filters), jsk_rosbag_tools samples/
* [jsk_rosbag_tools] do not install the missing samples/ on ROS2
  The ROS2 binary jobs fail at make install with
  "jsk-rosbag-tools-3.0.3/samples: No such file or directory". samples/
  only has samples/data/.gitignore until the ROS1 download targets fill
  it, and the source package drops .gitignore files, so the directory does
  not exist on the buildfarm; ROS2 has no download target. Install only
  scripts/ on ROS2 (the ROS1 line is unchanged).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Kei Okada

3.0.3 (2026-11-03)
------------------
* Merge pull request `#1835 <https://github.com/jsk-ros-pkg/jsk_common/issues/1835>`_ from k-okada/ros-version-fallback-ament
  Fix ROS2 buildfarm binary jobs: ROS_VERSION without ros_environment, boost for jsk_topic_tools
* Merge pull request `#1834 <https://github.com/jsk-ros-pkg/jsk_common/issues/1834>`_ from pazeshun/array-to-heatmap
  [jsk_ros1_ros2_compat, jsk_topic_tools, jsk_rosbag_tools] Add array heatmap tools with ROS 1 and ROS 2 support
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
* Add array heatmap tools with ROS 1 and ROS 2 support
  - Render numeric MultiArray and scalar Image topics as heatmap images with optional cell values and configurable color scales
  - Add heatmap topics to bags while preserving original messages, recording timestamps, and connection or QoS metadata
  - Extend the compatibility layer with raw bag I/O and shared message type helpers
  - Add installation rules, documentation, and tests for both ROS versions
* Merge pull request `#1833 <https://github.com/jsk-ros-pkg/jsk_common/issues/1833>`_ from k-okada/release-3.0.2
  3.0.2
* Contributors: Kei Okada, Shun Hasegawa

3.0.2 (2026-11-02)
------------------

3.0.0 (2026-10-29)
------------------
* Merge pull request `#1826 <https://github.com/jsk-ros-pkg/jsk_common/issues/1826>`_ from k-okada/ros2-support
  Add ROS2 support to jsk_ros1_ros2_compat, dynamic_tf_publisher, jsk_topic_tools, jsk_tools, audio_video_recorder, jsk_data, image_view2, jsk_rosbag_tools
* [jsk_rosbag_tools] add ROS2 support
  Single package.xml/CMakeLists.txt branched on $ROS_VERSION (ROS1-
  original lines inside the if("$ENV{ROS_VERSION}" ...) blocks, including
  catkin_download(...), left at their original indentation to minimize
  diff against master). Adds rosbag_compat.py, a local rosbag1/rosbag2
  (sqlite3-backed) compat shim, and rewrites bag_to_audio.py/compress.py/
  extract.py/info.py/merge.py/video.py/tf_static_to_tf.py as single
  ROS1/ROS2 dual-support scripts on top of it.
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* touching AMENT_IGNORE some packages
* Merge branch 'master' into fix-python3-shebang
* Merge pull request `#1819 <https://github.com/jsk-ros-pkg/jsk_common/issues/1819>`_ from k-okada/update_travis_0.5.28
  update jsk_travis 0.5.28 (new ROS repository key)
* jsk_rosbag_tools: pin to proglog==0.1.11
* Merge pull request `#1816 <https://github.com/jsk-ros-pkg/jsk_common/issues/1816>`_ from k-okada/noble-ros-o
  enable noble techfak ros-o test `#1814 <https://github.com/jsk-ros-pkg/jsk_common/issues/1814>`_
* jsk_rosbag_tools: add libjpeg and libwebp-dev
  pip install moviepy/Pillow requires dev libraries
  2025-04-05T10:29:31.1856757Z   warning: no previously-included files found matching '.readthedocs.yml'
  2025-04-05T10:29:31.1856903Z   warning: no previously-included files found matching 'codecov.yml'
  2025-04-05T10:29:31.1857118Z   warning: no previously-included files matching '.git*' found anywhere in distribution
  2025-04-05T10:29:31.1857331Z   warning: no previously-included files matching '*.pyc' found anywhere in distribution
  2025-04-05T10:29:31.1857650Z   warning: no previously-included files matching '*.so' found anywhere in distribution
  2025-04-05T10:29:31.1857788Z   no previously-included directories found matching '.ci'
  2025-04-05T10:29:31.1857874Z   adding license file 'LICENSE'
  2025-04-05T10:29:31.1858004Z   writing manifest file 'src/Pillow.egg-info/SOURCES.txt'
  2025-04-05T10:29:31.1858070Z   running build_ext
  2025-04-05T10:29:31.1858076Z
  2025-04-05T10:29:31.1858080Z
  2025-04-05T10:29:31.1858205Z   The headers or library files could not be found for jpeg,
  2025-04-05T10:29:31.1858340Z   a required dependency when compiling Pillow from source.
  2025-04-05T10:29:31.1858343Z
  2025-04-05T10:29:31.1858435Z   Please see the install instructions at:
  2025-04-05T10:29:31.1858586Z      https://pillow.readthedocs.io/en/latest/installation.html
* jsk_rosbag_tools: imageio:  downloading ffmpeg is no longer supported, see https://github.com/Zulko/moviepy/issues/493
* Contributors: Kei, Kei Okada, Yoshiki Obinata

2.2.16 (2025-01-06)
-------------------
* [ROS-O] fix for ROS-O (`#1802 <https://github.com/jsk-ros-pkg/jsk_common/issues/1802>`_)

  * jsk_rosbag_tools: use requirements.in.python3.12  for python3.12 (ubuntu 24.04)
  * jsk_rosbag_tools/CMakeLists.txt: $ENV{ROS_DISTRO} -. "$ENV{ROS_DISTRO}" for 24.04, which does not have ROS_DISTRO environment

* Contributors: Kei Okada

2.2.15 (2024-12-13)
-------------------

2.2.14 (2024-12-12)
-------------------
* [jsk_rosbag_tools][ros-o] only use STREQUAL to compare ROS_DISTRO in cmake (`#1807 <https://github.com/jsk-ros-pkg/jsk_common/issues/1807>`_)
* .github/forkflows/config.yml: add ROS-O test (`#1809 <https://github.com/jsk-ros-pkg/jsk_common/issues/1809>`_)
* [jsk_rosbag_tools] Fixed pillow version (`#1799 <https://github.com/jsk-ros-pkg/jsk_common/issues/1799>`_)

* Contributors: Iori Yanokura, Yoshiki Obinata

2.2.13 (2023-11-09)
-------------------
* [jsk_rosbag_tools] Use python3-catkin-pkg-modules when python3 is used (`#1784 <https://github.com/jsk-ros-pkg/jsk_common/issues/1784>`_)

  * [jsk_rosbag_tools] Use python3-catkin-pkg-modules when python3 is used

* set python2 for jsk_rosbag_tools (`#1781 <https://github.com/jsk-ros-pkg/jsk_common/issues/1781>`_)

  * set numpy version for python3
  * split requirements.in for python2 and 3
  * set scipy<1.9.0 to avoid build error with openblas
    https://github.com/scipy/scipy/issues/16308
  * install scipy to avoid numpy attribute error

* catch StopIteration when all images do not have stamp (`#1767 <https://github.com/jsk-ros-pkg/jsk_common/issues/1767>`_)
* jsk_rosbag_tools: version of jsk_common is 2.2.12 (`#1751 <https://github.com/jsk-ros-pkg/jsk_common/issues/1751>`_)
* [jsk_rosbag_tools] Fixed a bug when the specified fps is less than the fps of the topic in rosbag. (`#1750 <https://github.com/jsk-ros-pkg/jsk_common/issues/1750>`_)
* Add jsk_rosbag_tools package (`#1738 <https://github.com/jsk-ros-pkg/jsk_common/issues/1738>`_)
* [jsk_rosbag_tools] Add descriptions for static_tf_republisher.py.
* [jsk_rosbag_tools] Enable catkin_virtualenv for pip dependencies
* [jsk_rosbag_tools] Specify python version
* [jsk_rosbag_tools] logerr subprocess command if failed
* [jsk_rosbag_tools] Split test to avoid indigo's error
* [jsk_rosbag_tools] Drop installation of requirements.in and requirements.txt
* [jsk_rosbag_tools] Add dependencies of download data
* [jsk_rosbag_tools] Refactor test to print command log
* [jsk_rosbag_tools] Avoid raise ValueError on invalid compressed format.
* [jsk_rosbag_tools] Add resize_keeping_aspect_ratio_wrt_target_size to fix video
* [jsk_rosbag_tools] Fixed W503 line break before binary operator
* [jsk_rosbag_tools] Fixed E226 missing whitespace around arithmetic operator
* [jsk_rosbag_tools] Add show_progress_bar option
* [jsk_rosbag_tools] Add .wav ext
* [jsk_rosbag_tools] Add fps option
* [jsk_rosbag_tools] Add message to raise
* [jsk_rosbag_tools] Resize every frame
* [jsk_rosbag_tools] Fix bug when saving to local path with --image-topic
* [jsk_rosbag_tools] Allow to record mono8 topics for mask images
* [jsk_rosbag_tools] Fixed compr_type condition
* [jsk_rosbag_tools] Check topic exists
* [jsk_rosbag_tools] Fixed W503 line break before binary operator
* [jsk_rosbag_tools] Rename extract_audio to bag_to_audio
* [jsk_rosbag_tools] Fixed E225 missing whitespace around operator
* [jsk_rosbag_tools] Decompress as much as possible
* [jsk_rosbag_tools] Refactor dependencies
* [jsk_rosbag_tools] Enable python2 compatibility
* [jsk_rosbag_tools] Add shebang
* [jsk_rosbag_tools] chmod u+x test_jsk_rosbag_tools.py
* [jsk_rosbag_tools] Add bag_to_audio.py
* [jsk_rosbag_tools] Makedirs in extract_audio
* [jsk_rosbag_tools] Include AudioFileClip and VideoFileClip to prevent calling pygame.init()
* [jsk_rosbag_tools] chmod u+x
* [jsk_rosbag_tools] Fixed sample docs
* [jsk_rosbag_tools] Fixed bag to video docs
* [jsk_rosbag_tools] Import AudioFileClip and VideoFileClip
* [jsk_rosbag_tools] Use library's function
* [jsk_rosbag_tools] Seperate bag_to_video function as library
* [jsk_rosbag_tools] Add topic_name_to_file_name
* [jsk_rosbag_tools] Add makedirs library for python2
* [jsk_rosbag_tools] Set time-limit to 360.0
* [jsk_rosbag_tools] Modified sample bagfile to reduce test time
* [jsk_rosbag_tools] Set version to 2.2.11
* [jsk_rosbag_tools] Drop catkin virtualenv
* Add jsk_rosbag_tools package

* Contributors: Guilherme Affonso, Kei Okada, Naoto Tsukamoto, Shingo Kitagawa, Iory Yanokura

2.2.12 (2022-06-07)
-------------------

2.2.11 (2020-07-10)
-------------------

2.2.10 (2018-11-03)
-------------------

2.2.9 (2018-11-02)
------------------

2.2.8 (2018-11-01)
------------------

2.2.7 (2018-06-27)
------------------

2.2.6 (2018-01-05)
------------------

2.2.5 (2017-06-19)
------------------

2.2.4 (2017-06-14)
------------------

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

2.0.10 (2016-02-13)
-------------------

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

1.0.69 (2015-05-05 12:28)
-------------------------

1.0.68 (2015-05-05 09:49)
-------------------------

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

1.0.60 (2015-02-03 10:12)
-------------------------

1.0.59 (2015-02-03 04:05)
-------------------------

1.0.58 (2015-01-07)
-------------------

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

1.0.51 (2014-10-20 16:01)
-------------------------

1.0.50 (2014-10-20 01:50)
-------------------------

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

1.0.44 (2014-09-26 09:17)
-------------------------

1.0.43 (2014-09-26 01:08)
-------------------------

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

1.0.37 (2014-09-08)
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

1.0.16 (2014-04-19 23:29)
-------------------------

1.0.15 (2014-04-19 20:19)
-------------------------

1.0.14 (2014-04-19 12:52)
-------------------------

1.0.13 (2014-04-19 11:06)
-------------------------

1.0.12 (2014-04-18 16:58)
-------------------------

1.0.11 (2014-04-18 08:18)
-------------------------

1.0.10 (2014-04-17)
-------------------

1.0.9 (2014-04-12)
------------------

1.0.8 (2014-04-11)
------------------

1.0.7 (2014-04-10)
------------------

1.0.6 (2014-04-07)
------------------

1.0.5 (2014-03-31)
------------------

1.0.4 (2014-03-29)
------------------

1.0.3 (2014-03-19)
------------------

1.0.2 (2014-03-12)
------------------

1.0.1 (2014-03-07)
------------------

1.0.0 (2014-03-05)
------------------
