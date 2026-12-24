^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-24)
------------------
* Updated the K1 lie-down and get-up policy and renamed the lie-down
  modes to ``MimicLieFaceDown`` and ``MimicLieFaceUp``.
* Made the Sim2Real bad orientation failsafe configurable at launch.
  It remains enabled by default.
* Contributors: Kiwoong Park

0.8.0 (2026-12-23)
------------------
* Enabled synchronous 1 kHz control over DYNAMIXEL Hub UDP on all K1 revisions.
* Integrated Cyclo Agent and s6-overlay to manage and log bringup, Sim2Real
  and the Zenoh daemon independently.
* Enabled Zenoh shared memory and restored the default ROS domain ID to 0
  for supervised services.
* Updated container startup to reuse the existing Docker image.
* Added lie-down motions and automatic get-up motion selection
  based on IMU tilt.
* Improved initial yaw alignment in BlinkMimic and SuperMimic.
* Contributors: Youngho Cho, Woojin Wie, Kiwoong Park, Wonho Yun, GyuH13

0.7.1 (2026-12-08)
------------------
* Raised the K1 teleop input timeout from 5 to 300 seconds before the
  Sim2Real failsafe forces Damping.
* Contributors: Kiwoong Park

0.7.0 (2026-12-07)
------------------
* Added GPU-first Sim2Real policy inference with an explicit CPU option and
  automatic CPU fallback.
* Updated the K1 Docker setup to use the NVIDIA runtime and retain TensorRT
  engines across container replacements.
* Added the K1 safety controller, which limits ankle pitch torque by angle
  and caps lower-body motor torque on all K1 revisions.
* Contributors: Kiwoong Park, Woojin Wie

0.6.0 (2026-12-07)
------------------
* Added K1 rev3 support and made it the default for hardware, MuJoCo, and RViz.
* Added model revision selection to ``run_k1_tmux.sh`` for hardware and MuJoCo.
* Contributors: Woojin Wie

0.5.0 (2026-11-23)
------------------
* Added adaptive phase clocks and low-speed activation.
* Added frame-major observation history.
* Added Mimic entry-posture validation.
* Added per-policy action transitions.
* Added policy output validation, retry, and recovery.
* Expanded RadioMaster selection to 200 entries and improved configuration
  diagnostics.
* Added a dedicated input executor and input-gap diagnostics.
* Added BlinkMimic and SuperMimic deployment.
* Improved API heartbeat and velocity authority handling.
* Hardened sensor validation, command publication, and emergency damping.
* Improved realtime service request safety.
* Improved policy fault diagnostics.
* Added external Sim2Real asset discovery and the K1 natural walking policy.
* Contributors: Kiwoong Park, Woojin Wie

0.4.0 (2026-11-19)
------------------
* Added the K1 rev2 model for ROS 2 and MuJoCo. Use ``model:=k1_rev2``
  to select it. K1 rev1 remains the default.
* Contributors: Woojin Wie, Wonho Yun

0.3.0 (2026-10-07)
------------------
* Added configurable interpolation of joint targets and PD gains when entering
  a policy from another policy or a posture state.
* Contributors: Kiwoong Park

0.2.3 (2026-09-29)
------------------
* Allowed RC input with nonzero hardware error codes without triggering
  teleoperation timeout and failsafe damping solely due to those codes.
* Added throttled warnings with hardware error codes in decimal and hexadecimal.
* Removed the BMS remaining energy from the HAT sensor
* Contributors: Kiwoong Park, Wonho Yun

0.2.2 (2026-09-14)
------------------
* Update K1 model with revised inertial properties and mesh files
* Fixed viewer camera controls to compile with MuJoCo 3.11.0 and newer
  while preserving compatibility with earlier versions.
* Contributors: Wonho Yun, Kiwoong Park

0.2.1 (2026-09-01)
------------------
* Added a separate timeout that zeros stale manual velocity commands before
  the full teleoperation input-loss failsafe.
* Preserved existing timeout behavior when ``vel_command_timeout`` is omitted.
* Contributors: Kiwoong Park

0.2.0 (2026-08-26)
------------------
* Added K1 MuJoCo sim2sim support with a ``ros2_control`` hardware interface,
  interactive viewer, gantry controls, and simulation diagnostics.
* Added RadioMaster USB hardware input and DualSense and keyboard teleoperation
  plugins for development and sim2sim testing.
* Added the new MuJoCo and RadioMaster hardware interface packages to the
  metapackage, together with their launch and validation tests.
* Changed the IP address used for E2D2 UDP communication.
* Contributors: Kiwoong Park, Eunsung Kim

0.1.2 (2026-08-12)
------------------
* Added the current limit parameters to the DYNAMIXEL GPIOs
* Changed the RadioMaster Pocket ``linear_x`` channel from ``CH2`` to ``CH3``
  to use the left stick.
* Contributors: Wonho Yun, Kiwoong Park

0.1.1 (2026-07-30)
------------------
* Updated the port name for the E2D2 UDP communication
* Modified the RadioMaster channel labels to match the actual channels
* Contributors: Wonho Yun, Eunsung Kim

0.1.0 (2026-07-24)
------------------
* First functional release of the AI Sapiens K1 stack: robot description,
  bringup, ros2_control controllers, interfaces, and the ONNX sim2real runtime.
* Added s6-managed robot services to the Docker deployment environment.
* Added CI workflows for build, test, and lint.
* Contributors: Woojin Wie, Kiwoong Park, Wonho Yun, Eunsung Kim, Youngho Cho

0.0.3 (2026-07-20)
------------------
* Updated the inertia values for the ankle
* Contributors: Wonho Yun

0.0.2 (2026-07-15)
------------------
* Separated the head from the torso and saved it as a separate mesh file
* Updated the inertia values for the ankle and torso
* Contributors: Wonho Yun

0.0.1 (2026-06-25)
------------------
* Initial release.
* Contributors: Woojin Wie
