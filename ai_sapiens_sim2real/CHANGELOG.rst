^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ai_sapiens_sim2real
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-24)
------------------
* Updated the K1 lie-down and get-up policy and motion files under
  ``mimic/lie_and_get_up``.
* Renamed ``MimicLieProne`` to ``MimicLieFaceDown`` and ``MimicLieSupine`` to
  ``MimicLieFaceUp``. Selectors 201 and 202 are unchanged.
* Added the ``bad_orientation_failsafe_enabled`` launch argument (default
  ``true``). Disabling it preserves Mimic entry checks and action limits.
* Contributors: Kiwoong Park

0.8.0 (2026-12-23)
------------------
* Added ``select_by_orientation`` for Mimic motions. K1 selector 200 chooses
  the closest get-up motion at entry if the starting tilt is within 35 degrees.
* Added face-down and face-up lie-down motions on selectors 201 and 202.
  Both finish in Damping. The new ``within`` setting allows a teleop return
  to Velocity for the first 3 and 4 seconds, respectively.
* Improved initial yaw alignment in BlinkMimic and SuperMimic.
* Added validation for duplicate names in ``state_behaviors``.
* Contributors: Kiwoong Park

0.7.1 (2026-12-08)
------------------
* Raised the K1 teleop input timeout from 5 to 300 seconds before the
  failsafe forces Damping.
* Contributors: Kiwoong Park

0.7.0 (2026-12-07)
------------------
* Added the ``device`` launch argument. The default ``gpu`` runs cached
  TensorRT 11.4 FP32 engines and falls back to CPU per policy; ``cpu`` uses
  ONNX Runtime only.
* Woke the GPU ahead of each policy step to avoid the Jetson wake-up latency.
* Optimized ONNX Runtime CPU inference with full graph optimization and two
  intra-op threads.
* Contributors: Kiwoong Park, Woojin Wie

0.6.0 (2026-12-07)
------------------
* None

0.5.0 (2026-11-23)
------------------
* Added adaptive phase clocks with low-speed activation.
* Added frame-major observation history support.
* Added Mimic entry-posture validation to reject unsafe motion transitions and
  unified motion playback across Mimic policies.
* Added per-policy action transition settings.
* Added action limit, non-finite output, and inference-error detection with
  bounded retries, observation-history recovery, and asynchronous diagnostic
  capture.
* Expanded RadioMaster policy selection to 200 entries and improved policy and
  asset configuration error messages.
* Isolated sensor and teleoperation callbacks in a dedicated input executor,
  added early input-gap diagnostics, and cached joint-state mappings.
* Added BlinkMimic and SuperMimic deployment with shared-policy loading and
  configuration-driven observations.
* Added configurable API heartbeat enforcement, session-scoped command
  velocity expiry, optional neutral-entry checks, and manual velocity override.
* Hardened sensor validation, executor exception reporting, joint-command
  publication recovery, and emergency damping.
* Improved realtime service request safety.
* Improved policy fault diagnostics.
* Added external policy asset discovery and the K1 natural walking policy.
* Contributors: Kiwoong Park, Woojin Wie

0.4.0 (2026-11-19)
------------------
* None

0.3.0 (2026-10-07)
------------------
* Added configurable smoothstep interpolation of joint targets and PD gains
  for policy-to-policy and posture-to-policy transitions to reduce abrupt robot
  motion caused by sudden command changes.
* Separated validated policy targets from controller-owned command transitions,
  using the last published command as the interpolation starting point.
* Added validation for transition settings and tests for interpolation timing,
  unavailable targets, partial joint mappings, reset, and disabled transitions.
* Contributors: Kiwoong Park

0.2.3 (2026-09-29)
------------------
* Added RadioMaster hardware error warnings with decimal and hexadecimal codes,
  throttled to once per second and separate from input validation.
* Contributors: Kiwoong Park

0.2.2 (2026-09-14)
------------------
* None

0.2.1 (2026-09-01)
------------------
* Added a separate timeout that zeros stale manual velocity commands before
  the full teleoperation input-loss failsafe.
* Preserved existing timeout behavior when ``vel_command_timeout`` is omitted.
* Contributors: Kiwoong Park

0.2.0 (2026-08-26)
------------------
* Added DualSense and keyboard teleoperation input plugins with interactive
  terminal dashboards and persistent mimic selection.
* Added configurable teleoperation mappings for DualSense, keyboard, and
  RadioMaster Pocket controllers.
* Expanded unit and mode-transition smoke tests for the new input paths.
* Contributors: Kiwoong Park

0.1.2 (2026-08-12)
------------------
* Changed the RadioMaster Pocket ``linear_x`` channel from ``CH2`` to ``CH3``
  to use the left stick.
* Contributors: Kiwoong Park

0.1.1 (2026-07-30)
------------------
* None

0.1.0 (2026-07-24)
------------------
* Added the realtime control loop running ONNX policies and publishing joint impedance commands.
* Added the mode state machine with teleop-driven transitions, startup gating, and layered failsafes.
* Added Manual/API authority arbitration with warmup, heartbeat watchdog, and release blocking.
* Added mimic policy runtimes with reference-motion playback and squat and dance assets.
* Added the Radiomaster Pocket teleop input plugin.
* Added YAML-driven state, behavior, and policy asset configuration with startup validation.
* Documented the runtime in a package README and added unit and mode transition smoke tests.
* Contributors: Kiwoong Park, Woojin Wie, Wonho Yun, Eunsung Kim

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
