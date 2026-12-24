^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* Clarified that ``RcStatus.hardware_ok`` is diagnostic and does not gate
  ``is_control_input_safe``; message fields are unchanged.
* Contributors: Kiwoong Park

0.2.2 (2026-09-14)
------------------
* None

0.2.1 (2026-09-01)
------------------
* None

0.2.0 (2026-08-26)
------------------
* Added the ``KeyboardInput`` message for keyboard teleoperation.
* Added the ``SetGantryHeight`` service for MuJoCo gantry control.
* Contributors: Kiwoong Park

0.1.2 (2026-08-12)
------------------
* None

0.1.1 (2026-07-30)
------------------
* None

0.1.0 (2026-07-24)
------------------
* Added the AI Sapiens interface set: RC status, joint impedance commands, mode status,
  API heartbeat, observations, and mode request/list services.
* Contributors: Woojin Wie, Eunsung Kim, Kiwoong Park

0.0.3 (2026-07-20)
------------------
* Removed the redundant ``RcDiagnostics`` interface.
* Removed the unused RC debug topic field.

0.0.2 (2026-07-15)
------------------
* Removed hardware-specific control table addresses from the public RC interfaces.

0.0.1 (2026-06-25)
------------------
* Initial release.
* Contributors: Woojin Wie
