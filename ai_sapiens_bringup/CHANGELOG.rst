^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens_bringup
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-24)
------------------
* None

0.8.0 (2026-12-23)
------------------
* Added ``control_cpu`` to set CPU affinity for the controller update loop.
  On Jetson Orin NX hardware, it defaults to CPU 2 when available.
* Added the DYNAMIXEL hardware interface as a runtime dependency.
* Contributors: Woojin Wie

0.7.1 (2026-12-08)
------------------
* None

0.7.0 (2026-12-07)
------------------
* Started the K1 safety controller on hardware and in MuJoCo. The
  ``ankle_torque_guard`` launch argument, enabled by default on all K1 revisions,
  applies its angle-dependent ankle pitch limits.
* Contributors: Woojin Wie

0.6.0 (2026-12-07)
------------------
* Default to K1 rev3 in the hardware and MuJoCo launch files.
* Contributors: Woojin Wie

0.5.0 (2026-11-23)
------------------
* None

0.4.0 (2026-11-19)
------------------
* Added ``model:=k1_rev2`` selection to the hardware and MuJoCo K1
  launch files. K1 rev1 remains the default.
* Contributors: Woojin Wie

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
* Added MuJoCo sim2sim bringup for K1.
* Contributors: Kiwoong Park

0.1.2 (2026-08-12)
------------------
* None

0.1.1 (2026-07-30)
------------------
* Modified the RadioMaster channel labels to match the actual channels
* Contributors: Eunsung Kim

0.1.0 (2026-07-24)
------------------
* Added the K1 bringup launch and controller configuration: controller manager, joint impedance controller, and RC broadcaster.
* Added HAT-backed RC status reporting and mock hardware support.
* Contributors: Woojin Wie, Eunsung Kim, Wonho Yun

0.0.3 (2026-07-20)
------------------
* None

0.0.2 (2026-07-15)
------------------
* None

0.0.1 (2026-06-25)
------------------
* Initial release.
* Contributors: Woojin Wie
