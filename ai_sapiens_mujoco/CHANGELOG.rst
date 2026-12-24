^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens_mujoco
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-24)
------------------
* None

0.8.0 (2026-12-23)
------------------
* None

0.7.1 (2026-12-08)
------------------
* None

0.7.0 (2026-12-07)
------------------
* Applied per-joint torque limits in the MuJoCo simulation.
* Contributors: Woojin Wie

0.6.0 (2026-12-07)
------------------
* None

0.5.0 (2026-11-23)
------------------
* None

0.4.0 (2026-11-19)
------------------
* None

0.3.0 (2026-10-07)
------------------
* None

0.2.3 (2026-09-29)
------------------
* None

0.2.2 (2026-09-14)
------------------
* Fixed viewer camera controls to compile with MuJoCo 3.11.0 and newer
  while preserving compatibility with earlier versions.
* Contributors: Kiwoong Park

0.2.1 (2026-09-01)
------------------
* None

0.2.0 (2026-08-26)
------------------
* Added the K1 MuJoCo simulation and viewer for sim2sim testing with
  ``ros2_control``.
* Added gantry controls for lowering, releasing, and restoring the robot to an
  upright hanging pose.
* Added viewer controls for geometry, collisions, centers of mass, contact
  forces, diagnostics, and mouse perturbations.
* Separated the MuJoCo ``ros2_control`` system interface into the
  ``mujoco_hardware_interface`` package.
* Integrated MuJoCo through the ROS 2 ``mujoco_vendor`` package.
* Contributors: Kiwoong Park
