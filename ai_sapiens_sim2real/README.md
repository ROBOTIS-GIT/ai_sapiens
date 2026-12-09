# ai_sapiens_sim2real

`ai_sapiens_sim2real` runs ONNX control policies on an AI Sapiens robot. It
loads and validates the mode configuration and all policy assets at startup,
selects control authority and behavior at runtime, performs policy inference in
a realtime-oriented loop, and publishes joint position/gain commands.

> [!CAUTION]
> Joint command publishing is enabled by default. Before running on hardware,
> verify the controller joint order, policy assets, ROS topics, and that the
> operator can select the configured Damping state. Use
> `command_publisher_enabled:=false` for a non-actuating startup check.

## Runtime at a glance

The package deliberately separates mode selection from policy execution:

```text
ROS callbacks
  IMU / joint states / teleop / API heartbeat / cmd_vel
                         |
                         v
                  SharedControlData
                         |
       realtime loop: sense -> decide -> act -> command
                         |        |       |         |
                         |        |       |         +-> joint command publisher
                         |        |       +-----------> PolicyController
                         |        +-------------------> ModeController
                         +----------------------------> sensor handles
```

Each control tick follows this order:

1. `sense`: copy callback data into the realtime state.
2. `decide`: select failsafe, authority, velocity source, and active behavior.
3. `act`: enter or update the selected policy runtime.
4. `command`: publish position, feedforward, stiffness, and damping commands.

A transition into a policy is applied before `act`, so the new policy enters
and infers on the same tick.

## Startup sequence

Startup intentionally validates configuration before waiting for live sensors:

1. Load and validate the root YAML.
2. Resolve every policy asset and parse every policy `sim2real.yaml`.
3. Load all ONNX models and initialize command output.
4. Emit the `[startup_preflight]` log.
5. Wait for one valid teleop plugin sample.
6. Start the realtime thread and wait for required IMU, joint-state, and
   teleop inputs.
7. Reset the controllers and begin the control loop.

This ordering makes a malformed root config, missing asset, invalid policy
config, or ONNX loading failure visible before sensor startup waits.

The mode runtime starts in `state_machine.initial`, which is `Damping` in the K1 configuration.
Even after inputs are ready, the startup gate holds that state until the
teleop input matches either `DampingRequested` or `ReadyPoseRequested`.

## Mode model

The active mode has two independent dimensions.

### Terminology

| Term | Example | Meaning |
| --- | --- | --- |
| State | `Velocity` | A named FSM node under `state_machine.states`; owns transitions and references a behavior through `run`. |
| Behavior | `velocity_policy` | A named execution configuration under `state_behaviors`. |
| Behavior kind | `policy` | The execution category: `damping`, `posture`, `policy`, `mimic`, or `wbc_teleop`. |
| Authority | `MANUAL` | Who owns commands and mode selection: `MANUAL`, `API_WARMUP`, or `API`. |

### Behavior

| Kind | Purpose |
| --- | --- |
| `damping` | Hold measured joint positions with configured damping and zero stiffness. |
| `posture` | Interpolate from measured positions to a configured target posture. |
| `policy` | Run an ONNX policy using its own `sim2real.yaml`. |
| `mimic` | Run a policy with reference-motion playback; internally a policy behavior. |
| `wbc_teleop` | Run a whole-body teleoperation policy (GR00T SONIC encoder/decoder, MorphMimic) on an operator device's reference stream; a mimic-family policy behavior. See [WBC teleop](#wbc-teleop). |

States and transitions are defined under `state_machine`. A concrete state
references one entry under `state_behaviors` through its `run` field. Abstract
states can provide inherited transitions but cannot become active.

### Authority

| Authority | Velocity owner | Mode selection |
| --- | --- | --- |
| `MANUAL` | Teleop input | Teleop FSM transitions |
| `API_WARMUP` | Zero velocity | Holds the current state |
| `API` | `/cmd_vel` | Mode request service |

By default, moving the teleop stick beyond the neutral threshold overrides
`/cmd_vel` on all axes. Centering the stick returns control to `/cmd_vel`.
Set `authority.teleop_overrides_cmd_vel: false` to use only `/cmd_vel` in API mode.
When using `/cmd_vel`, velocity stays zero until a command received during or
after warmup is available. Each command expires one second after receipt.

API entry requires all of the following:

- a fresh rising edge of the configured API switch;
- a valid, advancing API heartbeat when `require_api_heartbeat` is true (default);
- an active state listed in `authority.api_entry.allowed_from_states`;
- teleop velocity within `velocity_neutral_threshold`;
- when `authority.api_entry.require_neutral_cmd_vel` is true (default), any fresh
  `/cmd_vel` must also be within `velocity_neutral_threshold`;
- completion of the configured warmup duration.

Holding the switch high after a rejected entry does not retry. Toggle it off
and on after correcting the rejection. When heartbeat is required, heartbeat loss
takes priority over a normal switch release and performs the conservative
manual handoff.

`ApiHeartbeat.sequence` must keep advancing. Repeated messages with an
unchanged sequence become stale even if they continue arriving. With the
requirement disabled, heartbeat status still reports the actual signal.

## Decision and safety priority

`ModeController::decide()` applies the system-wide priority below; the failsafe
checks themselves live in `failsafe_reason()` and the authority arbitration in
`compute_authority_change()`. The first matching condition wins.

1. joint command publication failure (11 consecutive failures)
2. teleop input timeout
3. teleop Damping input
4. internal Damping request
5. policy action-limit violation
6. bad orientation
7. startup gate
8. authority transition
9. velocity source and behavior-state request.

The first six entries select `state_machine.damping_state`, a concrete state with
a `kind: damping` behavior. An RT exception triggers one emergency command with
that same behavior's damping gains. When the field is omitted, the initial
state is used if it runs a damping behavior. Otherwise the configuration must
contain exactly one concrete damping state.
Action-limit and bad-orientation checks apply only while a policy behavior is active.

## Configuration

The launch file resolves `robot:=k1` to
`config/k1_config.yaml`. The root configuration connects the following
sections:

| Section | Responsibility |
| --- | --- |
| `robot_joint_order` | Command and feedback order shared by the runtime. |
| `policy_asset_roots` | Search roots for named policy assets. |
| `teleop_input` | Plugin, plugin YAML, velocity-command timeout, and watchdog timeout. |
| `teleop_conditions` | Semantic input conditions such as Damping or Velocity. |
| `selectors` | Selector-code to concrete-state mappings. |
| `state_machine` | Initial state, states, parents, and transitions. |
| `state_behaviors` | Damping, posture, policy, mimic, and WBC teleop execution details. |
| `authority` | API entry checks, warmup, and default velocity state. |
| `mimic_defaults` | Optional shared defaults for mimic playback. |

The reference configuration is
[`config/k1_config.yaml`](config/k1_config.yaml), and its Radiomaster mapping
is [`config/teleop/radiomaster_pocket.yaml`](config/teleop/radiomaster_pocket.yaml).
`teleop_input.vel_command_timeout` zeros a stale manual velocity command without
marking the teleop input unavailable. `teleop_input.timeout` triggers the full
input-loss failsafe. The velocity timeout must not exceed the input timeout; when
it is omitted, it inherits the input timeout for backward compatibility.

### Policy assets

An `asset` entry is resolved below each `policy_asset_roots` directory:

```text
<asset>/
  exported/
    policy.onnx
  params/
    sim2real.yaml
    <mimic motion>.csv       # mimic only
```

For example:

```yaml
policy_asset_roots:
  - ../assets/k1

state_behaviors:
  velocity_policy:
    kind: policy
    asset: locomotion/velocity/walk_default
```

This resolves to:

```text
assets/k1/locomotion/velocity/walk_default/exported/policy.onnx
assets/k1/locomotion/velocity/walk_default/params/sim2real.yaml
```

Use `policy_path` and `sim2real_yaml_path` together when the standard asset
layout is not suitable.

### WBC teleop

A `wbc_teleop` state runs a whole-body teleoperation policy inside sim2real,
synchronously on the policy tick like every other policy. The operator's
device relay does the device-side work (the shared PICO relay: tracking,
A+B+X+Y calibration, the reference window); sim2real does everything that
needs the robot. `model` selects the policy family:

| | `model: sonic` (GEAR-SONIC) | `model: morph` (MorphMimic) |
| --- | --- | --- |
| Reference | `/lerobot/k1/smpl_reference` (9 + 780: SMPL joints, roots, wrists) | `/lerobot/k1/human_reference` (9 + 1680: 10 x 24 joints, position + wxyz) |
| Asset | SONIC export: `training_contract.json`, `model_step_<N>_{encoder,decoder}.onnx` | native release: `manifest.json`, `k1.json`, `model_constants.h`, `human_packed.onnx` (checksums verified) |
| Observation | term-major 750-value history; robot-frame SMPL encoder input (POSE, heading fixed per epoch) or the robot-branch idle encoder (IDLE) | frame-major 930-value history; operator window turned onto the robot (heading and origin fixed per epoch), torso-relative human and heading goals; nominal-stand Motion goal (IDLE) |
| Inference | encoder (1591 → 64) and decoder (64 + 750 → 23) | one packed model (3821 → 29 canonical actions) |
| Action | clip 20, ramp over `ramp_seconds`, `target = nominal + scale · action` | the same, through the canonical-29 → K1 permutation |
| IDLE ↔ POSE | crossfade from the previous target (GR00T WBC server) | live target plus the switch-time offset, decaying (MorphMimic guard) |

Shared by both: joint range clamp, per-joint `slew_rates` and an estimated-effort
check (rejections use the policy action-fault budget), each switchable so a state
runs with its model's deployment settings (the deploy branch's `K1_WBC_*`):

| Setting | Key (default) | GEAR-SONIC | MorphMimic |
| --- | --- | --- | --- | --- |
| Action ramp | `ramp_seconds` (1.5) | 1.5 | 0 |
| IDLE ↔ POSE blend | `mode_transition_seconds` (2.0) | 2.0 crossfade | 2.0 initial offset |
| Target slew limit | `enforce_slew_limits` (true) | off | off (deployment: on) |
| Estimated effort | `enforce_effort_limit` (true) | off | on |
| Entry | `startup` (`transition`), `startup_seconds` (3.0) | transition 3 s | `initial_offset` 3 s |

`startup: transition` is sim2real's policy entry (`policy_action_transition`,
blending the previous command into the policy target); `initial_offset` follows
the live target plus the entry-time difference to the measured posture, decaying
over `startup_seconds`, as the MorphMimic guard does (its
`policy_action_transition` then only blends the gains in). Orientation is guarded by
the mimic-state failsafe of the mode controller, as for every mimic state.

```yaml
state_behaviors:
  teleop_gear_sonic:
    kind: wbc_teleop
    model: sonic
    asset: teleop/gear_sonic             # SONIC export: training_contract.json + model_step_<N>_{encoder,decoder}.onnx
    optional: true                    # start without the asset; the state is then unavailable
    reference_topic: /lerobot/k1/smpl_reference
    teleop_source: pico               # required: gates entry and ends the state
    policy_action_transition:         # entry blend, like the WBC's 3 s transition
      enabled: true
      duration: 3.0
    # ramp_seconds: 1.5
    # mode_transition_seconds: 1.0
    # reference_timeout: 0.2          # entering POSE needs a reference this fresh (K1: 0.3)
    # reference_hold_seconds: 1.0     # in POSE a gap this long holds the last window, then IDLE
    # entry_max_joint_speed: 0.5      # entry only from a stopped robot (teleop_robot_moving);
    # entry_max_angular_speed: 0.15   #   reselect the state to retry
    # entry_max_command: 0.05
    # slew_rates: [23 values, rad/s]  # default: the WBC K1 deployment's
  teleop_morph_mimic:
    kind: wbc_teleop
    model: morph
    asset: teleop/morph_mimic         # MorphMimic native release folder
    optional: true
    reference_topic: /lerobot/k1/human_reference
    teleop_source: pico
    policy_action_transition:
      enabled: true
      duration: 3.0
```

The asset folder is the model exactly as its WBC deploys it, validated at
load like the WBC does: a SONIC `training_contract.json` (joint order, nominal
pose, Kp/Kd, action scale, joint and effort limits, Isaac/K1 maps, encoder
selectors), or a MorphMimic release whose manifest checksums, packed layout
and frozen constants (`model_constants.h` against `k1.json`) must agree. Models are installed per robot under an asset
root (for example `/workspace/ai_sapiens_sim2real_external_assets/k1/teleop/`),
not committed. Entry and exit follow the operator device rules above; tracking
loss drops the relay to IDLE and the policy holds the stand. The SONIC math
matches the GR00T K1 native core and the MorphMimic math its native engine,
term for term (`test_wbc_teleop`; fixtures from
`test/data/wbc_teleop/generate_fixtures.py` and `generate_morph_fixtures.py`).

Reference headers carry, in slot 8, how old the newest operator capture already
was when the relay sent it; sim2real ages the reference from that capture, not
only from its arrival.

#### Cyclo-BFM: an ONNX policy with an operator device

Cyclo-BFM runs as a `kind: policy` state on the ONNX policy runtime with the
Cyclo human observation of ola31's `feature-cyclo-wbc` (57a6098,
`policy/cyclo_wbc/human_observation.*`, `CycloWbc*Command` messages, unmodified but
for formatting). Its `params/sim2real.yaml` names the observation
(`observations.cyclo_wbc_human: {schema: cyclo.wbc.smpl24.preview.v2, topic: ...}`);
the relay sends `CycloWbcPreviewCommand` (ten 50 Hz poses, header stamp = newest
capture), the window is aged from that capture, a tracking gap holds the last pose
and three seconds without input request `on_loss`. A `teleop_source` on a policy
behavior adds the operator session of the WBC teleop states (`OperatorSessionRuntime`):
the same entry gate, and the end of the session (stale status, OFF / emergency stop,
recalibration) requests `on_loss` at once. `optional: true` disables the state when
its asset is not installed.

```yaml
  teleop_cyclo_bfm:
    kind: policy
    asset: teleop/cyclo_bfm          # exported/policy.onnx, params/sim2real.yaml
    optional: true
    teleop_source: pico
```

#### Operator device (`teleop_source`)

A `wbc_teleop` behavior names its operator device from the root `teleop_sources`
map. Its relay reports the operator's session as `TeleopSourceStatus` (`mode`
OFF / IDLE / POSE, tracking, `calibrated`, `calibration_id`, advancing `sequence`),
so sim2real checks the person, not only the controller:

```yaml
teleop_sources:
  pico:
    status_topic: /ai_sapiens/teleop/pico/status   # TeleopSourceStatus
    status_timeout: 0.3                            # optional, seconds
    pose_switch: true                              # optional, default false (below)

state_behaviors:
  teleop_gear_sonic:
    kind: wbc_teleop
    teleop_source: pico
```

| Stage | Rule | Outcome |
| --- | --- | --- |
| Entry (checked first) | Device status fresh, tracking (connected, not frozen), calibrated, `mode` IDLE or POSE | Otherwise rejected (`teleop_source_stale`, `_not_tracking`, `_not_calibrated`, `_not_idle`) |
| Every tick | Status fresh, `mode` not OFF, same `calibration_id` as at entry | Otherwise `on_loss` (`teleop_source_stale`, `_stopped`, `_recalibrated`) |

A state may also be entered while the source is in POSE, for
example back from Velocity with the operator still driving: the first reference
after entry drives the robot from a new heading epoch, so the operator should
stand in the IDLE pose when requesting it (sim2real logs a warning).

Tracking loss during a session is not an exit: the relay drops POSE to IDLE and
the controller keeps the robot on its stand. On K1 the WBC teleop states
use the shared PICO relay (`ai_sapiens_groot_wbc`, `pico_relay/`), whose
A+B+X+Y calibration and emergency stop drive these rules.

`pose_switch: true` makes the operator's POSE the switch into teleoperation. The RC
only selects the teleop state: while the source is in IDLE the request waits
(`teleop_source_not_pose`) and the robot stays in its state (Velocity). A new POSE
(A+X) enters the selected state, with the same entry rules (a standing robot,
otherwise `teleop_robot_moving`; A+X twice or the RC switch asks again), and the
robot follows the operator at once, the startup offset carrying it from the measured
posture. Leaving POSE (A+X, or the relay's drop to IDLE on tracking loss) requests
`on_loss` (`operator_idle`). A status gap is never a new POSE.

#### Latent interface (SONIC models)

GR00T SONIC is an encoder (reference -> 64-value motion token) and a decoder
(token + robot history -> joint action). sim2real exposes the token in both
directions, the way the upstream GR00T SONIC VLA runner drives the C++ loop
(its "latent protocol v4"), as ROS 2 messages any Zenoh client can use
(`zenoh_ros2_sdk`, no ROS installation):

| Direction | Topic | Type | When |
| --- | --- | --- | --- |
| Output | `latent_topic` (default `/ai_sapiens/wbc/latent`) | `WbcLatent` | every policy step of a SONIC state: the token the decoder ran on, with `mode` (IDLE, POSE, LATENT), `state` and `checkpoint` |
| Input | `reference_topic` of an `input: latent` state | `WbcLatentCommand` | token chunks (1 to 64 tokens, `dt` apart), e.g. from a VLA |

`checkpoint` is `<source_checkpoint_sha256 first 16 hex>@<step>` from the
model's `training_contract.json`: tokens mean something only to their own
checkpoint, so a latent state drops chunks of another one (several SONIC
models can share a command topic). MorphMimic and Cyclo-BFM publish their
32-value latent on the same topic when their split graphs are installed
(MorphMimic in POSE only); neither accepts one.

An `input: latent` state (K1: `MimicLatentGearSonic`, not on the RC selector yet)
needs no operator device. It runs the decoder on the command's token for now
(`tokens[k]` belongs to `k * dt` after receipt; a newer chunk replaces it) and
holds the last token for `reference_timeout`; without a fresh token it runs the
encoder's IDLE stand. LATENT <-> IDLE switches blend over
`mode_transition_seconds`; ramp, entry transition, joint range, effort checks
and the tilt failsafe are the same as for the operator states. Sending
chunks of several tokens (the upstream VLA sends 40 every 0.4 s) keeps the
robot on the VLA's plan through network jitter.

```yaml
  teleop_gear_sonic_latent:
    kind: wbc_teleop
    model: sonic
    input: latent                     # operator (default) | latent
    asset: teleop/gear_sonic
    optional: true
    reference_topic: /ai_sapiens/wbc/latent_command
    # teleop_source: pico             # optional: end with that device's session
    # latent_topic: /ai_sapiens/wbc/latent   # "" disables the per-step output
```

#### Motion interface (SONIC models)

An `input: motion` state (K1: `MimicMotionGearSonic`, RC selector 206)
plays a generated robot motion through the SONIC robot encoder (the branch the
IDLE stand uses), for example from the Motion Mamba generator
(`motion_mamba_gen`, a container on a GPU host that publishes with
`zenoh_ros2_sdk`). The generator sends one `trajectory_msgs/JointTrajectory` per
generated window on `reference_topic`:

| Field | Content |
| --- | --- |
| `header.frame_id` | the motion's id; a new id starts a new motion |
| `joint_names` | `root_qw root_qx root_qy root_qz` and the model's 23 joints, in any order (others, such as `root_x/y/z`, are ignored) |
| `points` | 50 Hz frames; `time_from_start` counts from the start of the motion, each message continuing the previous one (at most 60 s per motion) |

The state plays a motion whose first window arrives while it runs (never one
received before entry), one frame per policy step, with the motion's heading
turned onto the robot's at its start. The encoder sees the frame for now and
nine more 0.1 s apart, so windows must arrive ahead of playback; the last
received frame holds for `reference_timeout`, then the motion is over (or its
generator stalled: it is not resumed) and the robot returns to the stand, or,
with `exit_after_motion: true` (K1), the state requests `on_loss` (Velocity) and
has to be entered again for the next motion. A new motion replaces a running one. MOTION <-> IDLE switches blend over
`mode_transition_seconds`; ramp, entry transition, joint range, effort checks
and the tilt failsafe are the same as for the operator states.

```yaml
  teleop_gear_sonic_motion:
    kind: wbc_teleop
    model: sonic
    input: motion                     # operator (default) | latent | motion
    asset: teleop/gear_sonic
    optional: true
    reference_topic: /motion_mamba/reference
```

## Build

ROS 2 Jazzy, the workspace package dependencies, and
[ONNX Runtime](https://github.com/microsoft/onnxruntime/releases) are
required. Install ONNX Runtime under `/usr/local`, or pass
`--cmake-args -DONNXRUNTIME_ROOT=<extracted directory>` to `colcon build`.

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to ai_sapiens_sim2real
source install/setup.bash
```

## Run

Start with command output disabled when validating a new configuration:

```bash
ros2 launch ai_sapiens_sim2real ai_sapiens_sim2real.launch.py \
  robot:=k1 \
  command_publisher_enabled:=false
```

After hardware, controllers, inputs, and policies have been verified:

```bash
ros2 launch ai_sapiens_sim2real ai_sapiens_sim2real.launch.py robot:=k1
```

### Inference device

With the default `device:=gpu`, each policy runs a TensorRT FP32 engine and
falls back to ONNX Runtime on CPU if the GPU is unavailable or fails. The node
logs the active device per policy. `device:=cpu` uses ONNX Runtime only.

The first start after adding or changing a policy builds its engine, which
takes a few seconds per policy on K1. Engines are cached under
`~/.cache/ai_sapiens_sim2real/tensorrt`, kept in a Docker volume.

The arm64 image installs TensorRT 11.4 for L4T R39.2. Build with
`--build-arg INSTALL_JETSON_TENSORRT=0` for a CPU-only image.

Useful launch arguments include:

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot` | `k1` | Selects `config/<robot>_config.yaml`. |
| `device` | `gpu` | Prefer TensorRT FP32 or select ONNX Runtime with `device:=cpu`. |
| `gpu_wakeup` | `true` | Wake the GPU ahead of each policy step to avoid its wake-up latency. |
| `imu_topic` | `/imu_sensor_broadcaster/imu` | Required IMU input. |
| `joint_states_topic` | `/joint_states` | Required joint feedback. |
| `control_rate` | `1000.0` | Command loop rate in Hz. |
| `wait_for_ready_timeout` | `30.0` | Input startup timeout; `0` disables it. |
| `joint_command_topic` | `/joint_group_impedance_controller/commands` | Command output. |
| `command_publisher_enabled` | `true` | Enables hardware command publishing. |
| `enforce_position_limits` | `false` | Applies active-policy position limits. |
| `thread_priority` | `50` | Requested FIFO realtime priority. |
| `lock_memory` | `true` | Requests memory locking for the RT thread. |
| `require_api_heartbeat` | `true` | Require an advancing heartbeat for API authority. |
| `api_heartbeat_topic` | `/ai_sapiens/api_heartbeat` | API heartbeat input. |
| `api_heartbeat_timeout` | `0.2` | Advancing-sequence watchdog timeout. |
| `cmd_vel_topic` | `/cmd_vel` | API velocity command input. |
| `set_mode_by_name_service` | `/ai_sapiens/set_mode_by_name` | Set mode service. |
| `status_log_enabled` | `false` | Enables periodic control-loop status logs. |
| `detailed_status_log` | `false` | Adds sensor/action previews to status logs. |
| `debug_publish_enabled` | `false` | Enables observation and action debug topics. |

Run the following to see the complete launch interface:

```bash
ros2 launch ai_sapiens_sim2real ai_sapiens_sim2real.launch.py --show-args
```

## ROS interfaces

Default runtime interfaces are:

| Direction | Name | Type |
| --- | --- | --- |
| Input | `/imu_sensor_broadcaster/imu` | `sensor_msgs/msg/Imu` |
| Input | `/joint_states` | `sensor_msgs/msg/JointState` |
| Input | `/ai_sapiens_rc/status` | `ai_sapiens_interfaces/msg/RcStatus` |
| Input | `/ai_sapiens/api_heartbeat` | `ai_sapiens_interfaces/msg/ApiHeartbeat` |
| Input | `/cmd_vel` | `geometry_msgs/msg/Twist` |
| Input | `teleop_sources` `status_topic` (per device) | `ai_sapiens_interfaces/msg/TeleopSourceStatus` |
| Input | `wbc_teleop` `reference_topic` (per topic) | `std_msgs/msg/Float64MultiArray` (reference v1: SMPL 789, human 1689) |
| Input | `wbc_teleop` `input: latent` `reference_topic` (per topic) | `ai_sapiens_interfaces/msg/WbcLatentCommand` |
| Input | `wbc_teleop` `input: motion` `reference_topic` (per topic) | `trajectory_msgs/msg/JointTrajectory` |
| Output | `wbc_teleop` `latent_topic` (SONIC states, default `/ai_sapiens/wbc/latent`) | `ai_sapiens_interfaces/msg/WbcLatent` |
| Output | `/joint_group_impedance_controller/commands` | `ai_sapiens_interfaces/msg/JointImpedanceCommand` |
| Output | `/ai_sapiens/mode_status` | `ai_sapiens_interfaces/msg/ModeStatus` |
| Service | `/ai_sapiens/set_mode_by_name` | `ai_sapiens_interfaces/srv/SetModeByName` |
| Service | `/ai_sapiens/list_modes` | `ai_sapiens_interfaces/srv/ListModes` |

The mode request service accepts requests only under full `API` authority while
the API switch is held and the configured heartbeat condition is satisfied. `ListModes` reports all
concrete states and the subset currently available to the service.

AI Sapiens-specific messages and services are defined in the shared
`ai_sapiens_interfaces` package rather than this runtime package.

When `debug_publish_enabled` is true, the node also publishes:

- `/policy_input/raw_observation`;
- `/policy_output/processed_action`.

## Testing

Build with tests enabled and run the package suite:

```bash
colcon build --packages-up-to ai_sapiens_sim2real \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select ai_sapiens_sim2real
colcon test-result --verbose
```

The suite covers configuration validation, state-machine and startup gates,
failsafe and authority priority, API/mimic handoffs, request-gate concurrency,
action helpers, gait timing, motion playback, and WBC teleop (model math
parity, entry gates, reference and latent inputs).

### Mode transition smoke tests

[`scripts/run_mode_smoke_tests.py`](scripts/run_mode_smoke_tests.py) runs
full-stack smoke scenarios. Each scenario starts a Zenoh RMW router, the
`ai_sapiens_bringup` stack with `use_mock_hardware:=true`, and the sim2real
node, then drives fake RC input and API heartbeats and verifies the resulting
`ModeStatus` sequence: active state, authority, and transition reason.
Scenarios cover the manual FSM path, teleop watchdog failsafes, and API
warmup, release, and heartbeat-loss handoffs.

Run inside the ROS container after sourcing the workspace (requires
`ai_sapiens_bringup` and `rmw_zenoh_cpp`):

```bash
python3 scripts/run_mode_smoke_tests.py                  # all scenarios
python3 scripts/run_mode_smoke_tests.py \
  --scenario manual_sequence --scenario api_teleop_watchdog_ready
```

The script runs every selected scenario, exits non-zero if any expected
sequence did not match, and writes per-scenario `zenoh.log`, `bringup.log`,
`driver.log`, and `sim2real.log` under `/tmp/ai_sapiens_mode_smoke/<scenario>/`.

## Code map

Recommended reading order:

1. [`src/sim2real_node.cpp`](src/sim2real_node.cpp): startup and component wiring.
2. [`src/control_loop.cpp`](src/control_loop.cpp): realtime loop and stage order.
3. [`src/controllers/mode_controller.cpp`](src/controllers/mode_controller.cpp):
   safety, authority, velocity, and state decision priority.
4. [`src/controllers/policy_controller.cpp`](src/controllers/policy_controller.cpp):
   policy loading, entry, per-tick execution, and command transition management.
5. [`src/policy/policy_runtime.cpp`](src/policy/policy_runtime.cpp): observation,
   ONNX inference, and validated target command generation.
   [`src/policy/wbc_teleop/wbc_teleop_runtime.cpp`](src/policy/wbc_teleop/wbc_teleop_runtime.cpp)
   runs the teleoperation policies on the same `PolicyRuntimeBase` interface
   ([`wbc_teleop_models.cpp`](src/policy/wbc_teleop/wbc_teleop_models.cpp): SONIC and
   MorphMimic models; [`sonic_core.cpp`](src/policy/wbc_teleop/sonic_core.cpp),
   [`morph_core.cpp`](src/policy/wbc_teleop/morph_core.cpp): observation and action math);
   [`src/sensor_handles/teleop_source_input_handle.cpp`](src/sensor_handles/teleop_source_input_handle.cpp)
   reads the operator device session they check.
6. [`src/config/root_config.cpp`](src/config/root_config.cpp): root schema and
   asset resolution.
7. [`src/config/sim2real_config.cpp`](src/config/sim2real_config.cpp): per-policy
   joint, observation, and action configuration.

The `mode_runtime` directory contains focused state-machine, authority runtime,
and startup helpers.
`SharedControlData` is the explicit data boundary between callbacks, mode
selection, policy execution, and command publication.
