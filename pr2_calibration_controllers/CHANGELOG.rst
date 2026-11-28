^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pr2_calibration_controllers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (unreleased)
------------------
* Port to ROS 2 (Jazzy) as ros2_control controllers (decision D47 of pr2_ros2): Joint, Wrist,
  Gripper and CasterCalibrationController, with ROS 1's state machines, parameters,
  ``~/is_calibrated`` service and ``~/calibrated`` topic. FakeCalibrationController is not built.
* The joints and actuators are reached through pr2_ros2_control's interfaces: joint effort and
  ``calibrated`` commands, actuator ``zero_offset`` commands, and the actuators' position,
  calibration reading and latched edges as GPIO state interfaces. The joints' reference positions
  are set by pr2_ros2_control. WristTransmission's position math is read from the robot
  description (``ros2_port.h``). CasterController is embedded in the caster calibration.
* "Already calibrated" at load and ``force_calibration`` are decided by calibrate_pr2.py, because
  a ros2_control controller cannot read interfaces before it is active.
* The 1 s ``sleep`` after a wrong transition (joint and caster) is a 1 s wait with zero effort
  instead of a stall of the realtime loop.
* Kept as in ROS 1, on purpose: the embedded velocity controllers' first update integrates over
  the time since the epoch, and the wrist roll search has no debounce and no direction check
  (both recorded in D47).

1.10.18 (2021-05-08)
--------------------

1.10.17 (2019-08-08)
--------------------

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
* Merge pull request `#387 <https://github.com/PR2/pr2_controllers/issues/387>`_ from k-okada/maintain
  change maintainer to ROS orphaned package maintainer
* Merge pull request `#369 <https://github.com/PR2/pr2_controllers/issues/369>`_ from muratsevim/hydro-devel
  std namespace prefix is added to isnan calls
* change maintainer to ROS orphaned package maintainer
* std namespace prefix is added to isnan calls
* Contributors: Kei Okada, Mehmet Murat Sevim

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
