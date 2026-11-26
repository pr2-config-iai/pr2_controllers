^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pr2_gripper_action
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (unreleased)
------------------
* Port to ROS 2 (Jazzy), rclcpp_action. Same node (``gripper_action_node``, run in the
  controller's namespace), action ``gripper_action``, topics ``command`` and ``state``,
  parameters ``goal_threshold`` 0.01, ``stall_velocity_threshold`` 1e-6, ``stall_timeout`` 0.1, and
  the same goal logic (success within the threshold, stall abort after the timeout unless
  max_effort is 0, 1 s grace for the setpoint check, 5 s watchdog).
* ROS 2 actions have no PREEMPTED status and a server can only cancel goals its client asked to
  cancel: a goal replaced by a new one, or dropped because the controller tracks another
  setpoint, ends ABORTED (ROS 1: PREEMPTED).
* Cancel requests are accepted for the active goal only; the stop command (current position,
  max_effort 0) is sent at once and the goal ends CANCELED right after. ROS 1 also sent the stop
  command when the goal that had been active last was cancelled after it had finished; ROS 2 does
  not pass cancel requests for finished goals to the server.
* After the setpoint check drops a goal, that state message is not evaluated further (ROS 1 went
  on to try to finish the goal again, which actionlib refused with an error).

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
* change maintainer to ROS orphaned package maintainer
* Contributors: Kei Okada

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
