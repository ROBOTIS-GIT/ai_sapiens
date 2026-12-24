^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package radiomaster_usb_hardware_interface
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* None

0.2.2 (2026-09-14)
------------------
* None

0.2.1 (2026-09-01)
------------------
* None

0.2.0 (2026-08-26)
------------------
* Added a ``ros2_control`` sensor interface that reads RadioMaster controllers
  directly through the Linux joystick API.
* Added configurable device, axis direction, RC channel defaults, and reconnect
  interval parameters.
* Added Linux joystick correction handling while preserving raw axis values for
  devices that report unusable correction data.
* Added safe HAT-compatible states while the controller is unavailable.
* Contributors: Eunsung Kim, Kiwoong Park
