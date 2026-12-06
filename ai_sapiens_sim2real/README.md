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
| Behavior kind | `policy` | The execution category: `damping`, `posture`, `policy`, or `mimic`. |
| Authority | `MANUAL` | Who owns commands and mode selection: `MANUAL`, `API_WARMUP`, or `API`. |

### Behavior

| Kind | Purpose |
| --- | --- |
| `damping` | Hold measured joint positions with configured damping and zero stiffness. |
| `posture` | Interpolate from measured positions to a configured target posture. |
| `policy` | Run an ONNX policy using its own `sim2real.yaml`. |
| `mimic` | Run a policy with reference-motion playback; internally a policy behavior. |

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
| `state_behaviors` | Damping, posture, policy, and mimic execution details. |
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

The same ONNX policy works with either device. The node prepares a CPU session
with full graph optimization, two intra-op threads, sequential execution, and
worker spinning disabled. With the default `device:=gpu`, it also loads the
TensorRT backend, builds a batch-one FP16 engine for the policy, and warms it
up before starting control. The node logs the active device per policy. If GPU
initialization or execution fails, it logs the reason and uses the CPU session
for that policy. Policies with runtime-dependent Gather indices stay on CPU to
preserve bounds errors and the controller's action fault handling. Use `device:=cpu` to skip GPU initialization entirely.

Engines persist under `$XDG_CACHE_HOME/ai_sapiens_sim2real/tensorrt` (default
`~/.cache/ai_sapiens_sim2real/tensorrt`). The cache key includes the ONNX
contents, external weights, GPU identity, TensorRT/CUDA versions, and builder
settings. Concurrent starts share a lock. Docker Compose mounts this cache in
a named volume across container replacements.

The arm64 Docker build installs the JetPack 6.0 / L4T R36.3 TensorRT SDK used
on K1. Use `--build-arg INSTALL_JETSON_TENSORRT=0` for a CPU-only image.
`docker/container.sh start` selects the NVIDIA container runtime when present.
When invoking Compose directly on Jetson, set `AI_SAPIENS_CONTAINER_RUNTIME=nvidia`.
Native builds enable the backend when the TensorRT and ONNX parser development
libraries and CUDA runtime SDK are found. They also require the ONNX protobuf,
Protobuf and OpenSSL development packages. CPU-only builds use ONNX Runtime.

Useful launch arguments include:

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot` | `k1` | Selects `config/<robot>_config.yaml`. |
| `device` | `gpu` | Prefer TensorRT FP16 or select ONNX Runtime FP32 with `device:=cpu`. |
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
action helpers, gait timing, and motion playback.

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
6. [`src/config/root_config.cpp`](src/config/root_config.cpp): root schema and
   asset resolution.
7. [`src/config/sim2real_config.cpp`](src/config/sim2real_config.cpp): per-policy
   joint, observation, and action configuration.

The `mode_runtime` directory contains focused state-machine, authority runtime,
and startup helpers.
`SharedControlData` is the explicit data boundary between callbacks, mode
selection, policy execution, and command publication.
