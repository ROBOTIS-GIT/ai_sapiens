^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens_joint_group_impedance_controller
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-24)
------------------
* None

0.8.0 (2026-12-23)
------------------
* Updated the control loop to keep applying the current command while
  the subscriber prepares the next one.
* Cleared stale commands on controller activation and deactivation.
* Contributors: Woojin Wie

0.7.1 (2026-12-08)
------------------
* None

0.7.0 (2026-12-07)
------------------
* None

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
* None

0.2.1 (2026-09-01)
------------------
* None

0.2.0 (2026-08-26)
------------------
* None

0.1.2 (2026-08-12)
------------------
* None

0.1.1 (2026-07-30)
------------------
* None

0.1.0 (2026-07-24)
------------------
* Added the joint group impedance controller applying position, feedforward,
  and gain commands atomically through ros2_control.
* Contributors: Woojin Wie

0.0.3 (2026-07-20)
------------------
* Renamed the package and controller to describe impedance command behavior.
* Moved the joint impedance command message to ``ai_sapiens_interfaces``.

0.0.2 (2026-07-15)
------------------
* Added atomic position, feedforward, proportional gain, and derivative gain commands.

0.0.1 (2026-06-25)
------------------
* Initial release.
* Contributors: Woojin Wie
