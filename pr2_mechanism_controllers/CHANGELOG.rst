^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pr2_mechanism_controllers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (unreleased)
------------------
* Pr2BaseController2: the feedforward (``feedforward_trans``, ``feedforward_rot``) is added to the
  ramped command for the wheels only, so the casters steer for the command as sent, and the
  state's ``command`` no longer contains it; ROS 1 added it in ``setCommand``, before the
  acceleration ramp. Below ``feedforward_trans_ramp`` m/s and ``feedforward_rot_ramp`` rad/s it
  scales down linearly to 0, so small commands that change sign are not turned into steps of the
  full feedforward. Both ramps default to 0, the full feedforward for any command, as in ROS 1.
* Pr2BaseController2: with ``steering_distance_per_radian`` > 0 the casters steer for one
  motion of the base, kept as the direction of (vx, vy, wz * caster radius) and counted as a
  line, which turns towards the command's direction by at most the commanded distance divided by
  ``steering_distance_per_radian``, or by ``min_steering_turn_rate`` * dT if that is more. Small
  commands that keep changing direction then barely turn the casters, and the casters always
  steer for a motion of the base they can roll along together. On activation the direction is
  the casters' mean direction. Both parameters default to 0, which steers each caster for the
  command at once, as ROS 1 did.
* Port to ROS 2 (Jazzy) as ros2_control controllers. The base is built:
  ``pr2_mechanism_controllers/Pr2BaseController2`` and ``pr2_mechanism_controllers/Pr2Odometry``
  (library ``pr2_mechanism_controllers_base``), plus all messages; and the grippers:
  ``pr2_mechanism_controllers/Pr2GripperController`` (library
  ``pr2_mechanism_controllers_gripper``). Pr2BaseController, CasterController,
  LaserScannerTrajController, the scripts and the ROS 1 tests are not ported (SetProfile.srv is
  not generated).
* The control and odometry math is ROS 1's (IAI's noetic-devel, with the feedforward terms and
  the wheel PID call order of 2024). Noetic's ``control_toolbox::Pid::computeCommand(error,
  error_dot, dt)`` and ``filters::MultiChannelTransferFunctionFilter`` are reproduced in
  ``ros1_compat.h`` so that the efforts are the same numbers (the Pid, ``Ros1Pid``, now lives in
  robot_mechanism_controllers' ``ros1_pid.h``, which ``ros1_compat.h`` includes; hence the new
  dependency on robot_mechanism_controllers, which ROS 1 also had).
* Joints come from ros2_control interfaces: position, velocity and effort state, effort command
  (the odometry reads position and velocity only). Geometry from the URDF as before.
* Parameters are the ROS 1 names with ``.`` for ``/`` (for example
  ``fl_caster_rotation_joint.position_controller.p``); YAML anchors are not supported by ROS 2
  parameter files, so the gains are written out.
* Pr2BaseController2: the command (``~/command``) goes through a RealtimeBuffer instead of a
  mutex; after activation the command is zero until a new one arrives (ROS 1 ramped towards
  the last command received before the restart for up to the timeout); on activation the casters
  keep their current angle (ROS 1 steered them to 0 or pi at the first zero command; kept while
  the port is tested); on deactivation the efforts are zeroed (ROS 1's controller manager zeroed
  them every cycle); the unused caster velocity controllers are not created.
* Both controllers need the state interface ``<caster joint>/calibrated`` (1 when calibrated,
  exported by pr2_ros2_control) and refuse to activate if a caster is not calibrated, as ROS 1
  refused to load (it checked ``JointState::calibrated_``).
  The refusal is a lifecycle FAILURE: the controller stays inactive and can be activated once
  the casters are calibrated.
* As ROS 1's ``starting()``, activation keeps the PID integrals, the velocity filter histories
  and the state publishing time (the first state message goes out on the first update).
* Pr2GripperController: ROS 1's update (PD on the gap with ``pid.p``/``pid.d``, effort limited to
  the command's ``max_effort`` when >= 0, state every 10th update, dt since the previous update).
  Joint position and velocity from state interfaces, effort command; the command
  (``~/command``, ``pr2_controllers_msgs/Pr2GripperCommand``) through a RealtimeBuffer instead of
  a RealtimeBox. Activation holds the current position with zero effort, as ROS 1's
  ``starting()``. It needs ``<joint>/calibrated``: activation fails (lifecycle FAILURE) if the
  joint is not calibrated (ROS 1 refused to load), and an update with an uncalibrated joint
  writes 0 (ROS 1 skipped the update; its controller manager had zeroed the effort).
  Deactivation zeroes the effort.
* Pr2Odometry: fixed-size SVD (no allocation in the loop); no tf_prefix;
  topics ``~/odom`` (named by odom_frame), ``~/state``, ``~/odometer``; with verbose the
  odometry matrix is filled by its own index (ROS 1 wrote every entry to the iteration index).

1.10.18 (2021-05-08)
--------------------
* 2to3 -w -f print . (`#401 <https://github.com/PR2/pr2_controllers/issues/401>`_)
* Contributors: Kei Okada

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
* Merge pull request `#390 <https://github.com/pr2/pr2_controllers/issues/390>`_ from k-okada/add_travis
  update travis.yml
* add fix for urdfmodel 1.0.0(melodic),
  since 12.04 have urdfmodel < 1.0.0, it will fail to compile on indigo, so we need to chaeck URDFDOM_version
* Contributors: Kei Okada

1.10.14 (2018-02-13)
--------------------
* Merge pull request `#389 <https://github.com/PR2/pr2_controllers/issues/389>`_ from k-okada/kinetic-devel
  - use Eigen3 instead of Eigen
* use Eigen3 instead of Eigen
* Merge pull request `#388 <https://github.com/PR2/pr2_controllers/issues/388>`_ from k-okada/add_missing_dep
  add missing dependency
* Merge pull request `#387 <https://github.com/PR2/pr2_controllers/issues/387>`_ from k-okada/maintain
  change maintainer to ROS orphaned package maintainer
* Merge pull request `#369 <https://github.com/PR2/pr2_controllers/issues/369>`_ from muratsevim/hydro-devel
  std namespace prefix is added to isnan calls
* mechanism_controllers: add missing pr2_msgs dependency
* change maintainer to ROS orphaned package maintainer
* std namespace prefix is added to isnan calls
* Contributors: Kei Okada, Mehmet Murat Sevim, Michael Görner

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
