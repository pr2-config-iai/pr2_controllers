^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package robot_mechanism_controllers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (unreleased)
------------------
* Port to ROS 2 (Jazzy) of the parts the PR2 calibration needs (library
  ``robot_mechanism_controllers``):

  * ``robot_mechanism_controllers/JointPositionController`` as a ros2_control controller (ROS 1's
    control law and parameters; ``~/command`` and ``~/state`` as before). The joint must be
    calibrated (``<joint>/calibrated`` state interface): activation fails otherwise (ROS 1
    refused to load), and an update with an uncalibrated joint sets the effort to 0 (ROS 1
    skipped it). The previous update time starts at configure (ROS 1: at load).
  * ``JointVelocityController`` as a class that controllers embed (not a plugin), as the
    calibration controllers used it. ROS 1's ``init(robot, NodeHandle)`` left the previous update
    time at 0, so the first update integrates over the time since the epoch; kept.
  * ``Ros1Pid`` (``ros1_pid.h``): Noetic ``control_toolbox::Pid`` with antiwindup off, both
    ``computeCommand`` overloads. Moved here from pr2_mechanism_controllers' ``ros1_compat.h``.

  The other ROS 1 controllers, the message, the scripts and ``posture.py`` are not ported.

1.10.18 (2021-05-08)
--------------------
* Fix for noetic, 2to3 -w -f print (`#401 <https://github.com/PR2/pr2_controllers/issues/401>`_)
* use install(PROGRAMS scripts/effort.py posture.py instaed of install(FILES (`#398 <https://github.com/PR2/pr2_controllers/issues/398>`_)
* add effort values in joint_trajectory_action_controller/state (`#397 <https://github.com/PR2/pr2_controllers/issues/397>`_)
* do not find deprecated boost signals package, it was not used either (`#395 <https://github.com/PR2/pr2_controllers/issues/395>`_)
* add missing / to constraints parameter,  This never worked before...
* Contributors: Kei Okada, Michael Görner, Shingo Kitagawa

1.10.17 (2019-08-08)
--------------------
* Remove actionlib typedefs defined in actionlib 1.12.0 (`#396 <https://github.com/PR2/pr2_controllers/issues/396>`_)
  * check actinlib_VERSION to removing re-typedef ResultPtr and FeedbackPtr https://github.com/ros/actionlib/issues/106
  * Remove actionlib typedefs defined upstream
    Signed-off-by: Shane Loretz <sloretz@osrfoundation.org>
* Contributors: Kei Okada, Shane Loretz

1.10.16 (2019-07-26)
--------------------
* Make sure to include the correct boost libraries.
  This follows the principle of "include what you use", and
  also should in theory fix the problems on the build farm.
  (`#394 <https://github.com/PR2/pr2_controllers/issues/394>`_)
  Signed-off-by: Chris Lalancette <clalancette@openrobotics.org>
* Contributors: Chris Lalancette

1.10.15 (2018-09-13)
--------------------

1.10.14 (2018-02-13)
--------------------
* Merge pull request `#388 <https://github.com/PR2/pr2_controllers/issues/388>`_ from k-okada/add_missing_dep
  add missing dependency
* Merge pull request `#387 <https://github.com/PR2/pr2_controllers/issues/387>`_ from k-okada/maintain
  change maintainer to ROS orphaned package maintainer
* robot_mechanism_controllers: add missing deps
* change maintainer to ROS orphaned package maintainer
* Contributors: Furushchev, Kei Okada

1.10.13 (2015-02-09)
--------------------
* Updated maintainership
* Contributors: dash

1.10.12 (2015-01-13)
--------------------

1.10.10 (2014-12-16)
--------------------

1.10.9 (2014-12-16)
-------------------
* Changelogs
* Added changelogs
* Changelogs; maintainership
* Contributors: TheDash

* Changelogs; maintainership
* Contributors: TheDash
