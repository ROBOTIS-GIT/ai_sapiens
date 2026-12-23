// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ai_sapiens_sim2real/config/root_config.hpp"
#include "ai_sapiens_sim2real/config/config_utils.hpp"
#include "ai_sapiens_sim2real/config/root_config_validator.hpp"
#include "ai_sapiens_sim2real/config/root_sections/state_machine_config.hpp"
#include "ai_sapiens_sim2real/mode_runtime/mode_state_machine.hpp"

using ai_sapiens_sim2real::ModeStateMachine;
using ai_sapiens_sim2real::RootConfig;
using ai_sapiens_sim2real::RootConfigValidator;
using ai_sapiens_sim2real::SelectorsConfig;
using ai_sapiens_sim2real::SharedControlData;
using ai_sapiens_sim2real::StateBehaviorsConfig;
using ai_sapiens_sim2real::StateMachineConfig;
using ai_sapiens_sim2real::TeleopConditionsConfig;

namespace
{
struct TestStateMachineConfig
{
  SharedControlData shared_data;
  StateBehaviorsConfig state_behaviors;
  TeleopConditionsConfig teleop_conditions;
  SelectorsConfig selectors;
  StateMachineConfig state_machine;

  explicit TestStateMachineConfig(const std::string & yaml)
  {
    shared_data.joint_map.controller_joint_names = {"joint"};
    const auto node = YAML::Load(yaml);
    state_behaviors = StateBehaviorsConfig::from_yaml(node, shared_data);
    teleop_conditions = TeleopConditionsConfig::from_yaml(node);
    selectors = SelectorsConfig::from_yaml(node);
    state_machine = StateMachineConfig::from_yaml(node, state_behaviors);
    RootConfigValidator(
      state_machine,
      state_behaviors,
      teleop_conditions,
      selectors).validate();
  }
};

ModeStateMachine make_runtime(const TestStateMachineConfig & config)
{
  return ModeStateMachine(
    config.state_machine,
    config.state_behaviors,
    config.teleop_conditions,
    config.selectors);
}

TestStateMachineConfig load_config(const std::string & yaml)
{
  return TestStateMachineConfig(yaml);
}

std::filesystem::path write_temp_config(const std::string & yaml)
{
  static int index = 0;
  const auto path = std::filesystem::temp_directory_path() /
    ("ai_sapiens_sim2real_root_config_test_" + std::to_string(++index) + ".yaml");

  std::ofstream file(path);
  file << yaml;
  return path;
}

std::string root_config_with_authority(const std::string & authority)
{
  return
    R"(
robot_joint_order: [joint]
teleop_input:
  plugin: test_plugin
  config: test_plugin.yaml
teleop_conditions:
  DampingRequested:
    input_code: 1
)"
    +
    authority +
    R"(
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
    Velocity:
      run: velocity_policy
    MimicSquat:
      run: mimic_run
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
  velocity_policy:
    kind: policy
    asset: test/velocity
  mimic_run:
    kind: mimic
    asset: test/mimic
)";
}

std::string root_config_with_teleop_timeouts(const std::string & timeout_fields)
{
  auto yaml = root_config_with_authority(
    R"(
authority:
  api_entry:
    allowed_from_states: [Damping, Velocity]
  default_velocity_state: Velocity
)"
  );
  const std::string marker = "  config: test_plugin.yaml\n";
  const auto marker_position = yaml.find(marker);
  if (marker_position == std::string::npos) {
    throw std::logic_error("teleop input config marker is missing from the test fixture");
  }
  yaml.insert(marker_position + marker.size(), timeout_fields);
  return yaml;
}

void write_test_plugin_config()
{
  const auto path = std::filesystem::temp_directory_path() / "test_plugin.yaml";
  std::ofstream file(path);
  file << "{}\n";
}

void expect_teleop_timeouts_rejected(
  const std::string & timeout_fields,
  const std::string & expected_error)
{
  write_test_plugin_config();
  RootConfig root_config(
    write_temp_config(root_config_with_teleop_timeouts(timeout_fields)));

  try {
    static_cast<void>(root_config.operator_command_input_options());
    FAIL() << "Expected teleop timeout configuration to be rejected";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find(expected_error), std::string::npos)
      << error.what();
  }
}

void expect_behavior_error(const YAML::Node & config, const std::string & expected_error)
{
  try {
    StateBehaviorsConfig::from_yaml(config, SharedControlData{});
    FAIL() << "Expected error: " << expected_error;
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find(expected_error), std::string::npos) << error.what();
  }
}

void expect_root_config_rejected(const std::string & authority)
{
  EXPECT_THROW(RootConfig(write_temp_config(root_config_with_authority(authority))),
      std::runtime_error);
}
}  // namespace


TEST(RootConfig, ReadsAuthorityConfig)
{
  const auto path =
    write_temp_config(
    R"(
robot_joint_order: [joint]
teleop_input:
  plugin: test_plugin
  config: test_plugin.yaml
teleop_conditions:
  DampingRequested:
    input_code: 1
authority:
  api_entry:
    warmup_duration: 2.5
    require_neutral_cmd_vel: false
    velocity_neutral_threshold: 0.2
    allowed_from_states: [Damping, Velocity]
  default_velocity_state: Velocity
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
    ReadyPose:
      run: damping
    Velocity:
      run: velocity_policy
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
  velocity_policy:
    kind: policy
    asset: test/velocity
)");

  RootConfig root_config(path);
  const auto & authority_config = root_config.authority_config();

  ASSERT_TRUE(authority_config.api_entry_warmup_duration);
  ASSERT_TRUE(authority_config.api_entry_velocity_neutral_threshold);
  EXPECT_DOUBLE_EQ(*authority_config.api_entry_warmup_duration, 2.5);
  EXPECT_FALSE(authority_config.api_entry_require_neutral_cmd_vel);
  EXPECT_FLOAT_EQ(*authority_config.api_entry_velocity_neutral_threshold, 0.2f);
  EXPECT_EQ(
    authority_config.api_entry_allowed_from_states,
    std::vector<std::string>({"Damping", "Velocity"}));
  EXPECT_EQ(authority_config.default_velocity_state, "Velocity");
}

TEST(RootConfig, RejectsInvalidGainsInStateBehaviors)
{
  SharedControlData shared_data;
  shared_data.joint_map.controller_joint_names = {"hip", "knee"};
  const auto config =
    YAML::Load(
    R"(
state_behaviors:
  damping:
    kind: damping
    damping: {values: [[3.0, 3.0]]}
  ready_pose:
    kind: posture
    stiffness: {hip: 0.0, knee: 100.0}
    damping: {values: [2.0, 4.0]}
    target_position: {values: [-0.2, 0.4]}
)");
  ASSERT_NO_THROW(StateBehaviorsConfig::from_yaml(config, shared_data));

  struct InvalidGain
  {
    const char * behavior;
    const char * field;
    const char * yaml;
  };
  for (const auto & gain : {
    InvalidGain{"damping", "damping", "{values: [[3.0, -1.0]]}"},
    InvalidGain{"ready_pose", "stiffness", "{knee: -1.0, hip: 0.0}"},
    InvalidGain{"ready_pose", "damping", "{values: [2.0, -1.0]}"},
    InvalidGain{"damping", "damping", "{values: [[3.0, .nan]]}"},
    InvalidGain{"ready_pose", "stiffness", "{knee: .inf, hip: 0.0}"},
    InvalidGain{"ready_pose", "damping", "{values: [2.0, -.inf]}"},
  })
  {
    auto invalid = YAML::Clone(config);
    invalid["state_behaviors"][gain.behavior][gain.field] = YAML::Load(gain.yaml);
    const auto path = std::string("state_behaviors.") + gain.behavior + "." + gain.field;
    SCOPED_TRACE(path);
    try {
      StateBehaviorsConfig::from_yaml(invalid, shared_data);
      FAIL() << "Expected invalid gain to be rejected";
    } catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find(path), std::string::npos) << error.what();
      EXPECT_NE(std::string(error.what()).find("knee"), std::string::npos) << error.what();
    }
  }
}

TEST(RootConfig, TeleopVelocityTimeoutDefaultsToInputTimeout)
{
  write_test_plugin_config();
  RootConfig root_config(
    write_temp_config(root_config_with_teleop_timeouts("  timeout: 0.7\n")));

  const auto options = root_config.operator_command_input_options();

  EXPECT_DOUBLE_EQ(options.teleop_input_timeout, 0.7);
  EXPECT_DOUBLE_EQ(options.teleop_vel_command_timeout, 0.7);
}

TEST(RootConfig, ReadsExplicitTeleopVelocityTimeout)
{
  write_test_plugin_config();
  RootConfig root_config(
    write_temp_config(
      root_config_with_teleop_timeouts(
        "  vel_command_timeout: 0.1\n"
        "  timeout: 0.2\n")));

  const auto options = root_config.operator_command_input_options();

  EXPECT_DOUBLE_EQ(options.teleop_input_timeout, 0.2);
  EXPECT_DOUBLE_EQ(options.teleop_vel_command_timeout, 0.1);
}

TEST(RootConfig, RejectsInvalidTeleopTimeoutsWithConfigPaths)
{
  expect_teleop_timeouts_rejected(
    "  timeout: 0.0\n", "teleop_input.timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  timeout: -0.1\n", "teleop_input.timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  timeout: .nan\n", "teleop_input.timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  timeout: .inf\n", "teleop_input.timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  vel_command_timeout: 0.0\n  timeout: 1.0\n",
    "teleop_input.vel_command_timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  vel_command_timeout: -0.1\n  timeout: 1.0\n",
    "teleop_input.vel_command_timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  vel_command_timeout: .nan\n  timeout: 1.0\n",
    "teleop_input.vel_command_timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  vel_command_timeout: .inf\n  timeout: 1.0\n",
    "teleop_input.vel_command_timeout must be finite and positive");
  expect_teleop_timeouts_rejected(
    "  vel_command_timeout: 1.1\n  timeout: 1.0\n",
    "teleop_input.vel_command_timeout must not exceed teleop_input.timeout");
}

TEST(AuthorityConfigValidation, AcceptsZeroWarmupAndNeutralThreshold)
{
  const auto path = write_temp_config(
    root_config_with_authority(
      R"(
authority:
  api_entry:
    warmup_duration: 0.0
    velocity_neutral_threshold: 0.0
    allowed_from_states: [Damping, Velocity]
  default_velocity_state: Velocity
)"));

  EXPECT_NO_THROW((void)RootConfig{path});
}

TEST(AuthorityConfigValidation, RejectsInvalidNumericValues)
{
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    warmup_duration: -0.1
    allowed_from_states: [Damping]
  default_velocity_state: Velocity
)");
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    warmup_duration: .nan
    allowed_from_states: [Damping]
  default_velocity_state: Velocity
)");
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    velocity_neutral_threshold: -0.1
    allowed_from_states: [Damping]
  default_velocity_state: Velocity
)");
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    velocity_neutral_threshold: .inf
    allowed_from_states: [Damping]
  default_velocity_state: Velocity
)");
}

TEST(AuthorityConfigValidation, RejectsEmptyOrDuplicateEntryStates)
{
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    allowed_from_states: []
  default_velocity_state: Velocity
)");
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    allowed_from_states: [Damping, Damping]
  default_velocity_state: Velocity
)");
}

TEST(AuthorityConfigValidation, RequiresNonMimicPolicyDefaultVelocityState)
{
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    allowed_from_states: [Damping]
  default_velocity_state: Damping
)");
  expect_root_config_rejected(
    R"(
authority:
  api_entry:
    allowed_from_states: [Damping]
  default_velocity_state: MimicSquat
)");
}

TEST(ModeStateMachine, DoesNotRequireMimicParentState)
{
  auto config =
    load_config(
    R"(
teleop_conditions:
  DampingRequested:
    input_code: 1
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
)");

  auto runtime = make_runtime(config);
  EXPECT_FALSE(runtime.is_mimic_state("Damping"));
  EXPECT_FALSE(runtime.is_mimic_state("Mimic"));
}

TEST(ModeStateMachine, TreatsStandaloneMimicBehaviorAsMimicState)
{
  auto config =
    load_config(
    R"(
teleop_conditions:
  DampingRequested:
    input_code: 1
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
    SoloMotion:
      run: solo_motion
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
  solo_motion:
    kind: mimic
    asset: mimic/solo
)");

  auto runtime = make_runtime(config);
  EXPECT_TRUE(runtime.behavior_for_state("SoloMotion").mimic);
  EXPECT_TRUE(runtime.is_mimic_state("SoloMotion"));
}

TEST(ModeStateMachine, FollowsSelectorTargetAndParentStateChain)
{
  auto config =
    load_config(
    R"(
teleop_conditions:
  MotionRequested:
    input_code: 4
selectors:
  motion_selector:
    table:
      200: Squat
state_machine:
  initial: Velocity
  states:
    Velocity:
      run: damping
      transitions:
        - when: MotionRequested
          select: motion_selector
    MotionGroup:
      abstract: true
    Squat:
      parent: MotionGroup
      run: squat
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
  squat:
    kind: mimic
    asset: mimic/squat
)");

  auto runtime = make_runtime(config);
  EXPECT_TRUE(runtime.is_mimic_state("Squat"));
  EXPECT_FALSE(runtime.is_mimic_state("Velocity"));
}

TEST(ModeStateMachine, ExpiredOverrideDoesNotFallBackToParentForTeleopOrHandoff)
{
  using namespace std::chrono_literals;
  const auto config =
    load_config(
    R"(
teleop_conditions:
  VelocityRequested: {input_code: 3}
  DampingRequested: {input_code: 1}
state_machine:
  initial: Damping
  states:
    Damping: {run: damping}
    Velocity: {run: walk}
    Motion:
      abstract: true
      transitions:
        - {when: VelocityRequested, to: Velocity}
        - {when: DampingRequested, to: Damping}
    LieDown:
      parent: Motion
      run: lie_down
      transitions:
        - {when: VelocityRequested, to: Velocity, within: 1.0}
    Squat: {parent: Motion, run: squat}
state_behaviors:
  damping: {kind: damping, damping: {values: [0.0]}}
  walk: {kind: policy, asset: test/walk}
  lie_down: {kind: mimic, asset: test/lie_down}
  squat: {kind: mimic, asset: test/squat}
)");
  const auto runtime = make_runtime(config);
  const ai_sapiens_sim2real::ModeFsmTeleopInput velocity{true, 3, 0};
  const auto request = [&](std::chrono::nanoseconds elapsed) {
      return runtime.resolve_state_request_with_trigger_rules("LieDown", velocity, {}, elapsed);
    };

  EXPECT_TRUE(request(0s));
  const auto at_deadline = request(1s);
  if (!at_deadline) {
    FAIL() << "at_deadline has no state request";
  }
  EXPECT_EQ(at_deadline->name, "Velocity");
  EXPECT_FALSE(request(1s + 1ns));
  EXPECT_TRUE(runtime.resolve_state_request_by_level_match("LieDown", velocity, 1s));
  EXPECT_FALSE(runtime.resolve_state_request_by_level_match("LieDown", velocity, 1s + 1ns));
  EXPECT_TRUE(runtime.resolve_state_request_by_level_match("Squat", velocity, 10s));
  const auto damping = runtime.resolve_state_request_with_trigger_rules(
    "LieDown", {true, 1, 0}, velocity, 10s);
  if (!damping) {
    FAIL() << "damping has no state request";
  }
  EXPECT_EQ(damping->name, "Damping");
}

TEST(ModeStateMachine, ClosestWhenOverridesAllAncestorsAndPreservesLocalOrder)
{
  using namespace std::chrono_literals;
  const auto config =
    load_config(
    R"(
teleop_conditions:
  MotionRequested: {input_code: 4}
selectors:
  motions: {table: {200: Squat}}
state_machine:
  initial: Damping
  states:
    Damping: {run: damping}
    Default:
      abstract: true
      transitions:
        - {when: MotionRequested, to: Damping}
    Group:
      abstract: true
      parent: Default
      transitions:
        - {when: MotionRequested, trigger: edge, select: motions}
        - {when: MotionRequested, trigger: edge, to: Walk, within: 1.0}
    Walk: {parent: Group, run: walk}
    Squat: {run: squat}
state_behaviors:
  damping: {kind: damping, damping: {values: [0.0]}}
  walk: {kind: policy, asset: test/walk}
  squat: {kind: mimic, asset: mimic/squat}
)");
  const auto runtime = make_runtime(config);
  const ai_sapiens_sim2real::ModeFsmTeleopInput neutral{true, 0, 0};
  const ai_sapiens_sim2real::ModeFsmTeleopInput motion{true, 4, 200};
  const ai_sapiens_sim2real::ModeFsmTeleopInput unknown{true, 4, 999};
  const auto first = runtime.resolve_state_request_with_trigger_rules(
    "Walk", motion, neutral, 0s);
  if (!first) {
    FAIL() << "first has no state request";
  }
  EXPECT_EQ(first->name, "Squat");
  const auto second = runtime.resolve_state_request_with_trigger_rules(
    "Walk", unknown, neutral, 0s);
  if (!second) {
    FAIL() << "second has no state request";
  }
  EXPECT_EQ(second->name, "Walk");
  EXPECT_FALSE(runtime.resolve_state_request_with_trigger_rules("Walk", motion, motion, 0s));
  EXPECT_FALSE(runtime.resolve_state_request_by_level_match("Walk", unknown, 2s));
}

TEST(StateMachineConfigValidation, RejectsInvalidTransitionWindows)
{
  auto yaml = YAML::Load(root_config_with_authority(""));
  auto transitions = yaml["state_machine"]["states"]["Velocity"]["transitions"];
  transitions.push_back(YAML::Load("{when: DampingRequested, to: Damping}"));
  for (const auto * value : {"0", "-1", ".nan", ".inf", "null", "abc", "[]"}) {
    SCOPED_TRACE(value);
    transitions[0]["within"] = YAML::Load(value);
    EXPECT_THROW(load_config(YAML::Dump(yaml)), std::runtime_error);
  }
}

TEST(StateMachineConfigValidation, ResolvesDampingIndependentlyOfInitialState)
{
  auto yaml = YAML::Load(root_config_with_authority(""));
  auto machine = yaml["state_machine"];
  machine["initial"] = "Velocity";
  const auto config = load_config(YAML::Dump(yaml));
  EXPECT_EQ(config.state_machine.initial_state_name(), "Velocity");
  EXPECT_EQ(config.state_machine.damping_state_name(), "Damping");

  machine["states"]["Brake"]["run"] = "damping";
  EXPECT_THROW(load_config(YAML::Dump(yaml)), std::runtime_error);
  machine["initial"] = "Brake";
  EXPECT_EQ(load_config(YAML::Dump(yaml)).state_machine.damping_state_name(), "Brake");
  machine["damping_state"] = "Damping";
  EXPECT_EQ(load_config(YAML::Dump(yaml)).state_machine.damping_state_name(), "Damping");

  machine["states"]["Abstract"]["abstract"] = true;
  for (const auto * invalid : {"Velocity", "Missing", "Abstract"}) {
    machine["damping_state"] = invalid;
    EXPECT_THROW(load_config(YAML::Dump(yaml)), std::runtime_error);
  }

  machine["damping_state"] = "Damping";
  machine["initial"] = "Abstract";
  EXPECT_THROW(load_config(YAML::Dump(yaml)), std::runtime_error);
}

TEST(StateMachineConfigValidation, RejectsSelectorTargetMissingState)
{
  EXPECT_THROW(load_config(
    R"(
teleop_conditions:
  MotionRequested:
    input_code: 4
selectors:
  motion_selector:
    table:
      200: MissingState
state_machine:
  initial: Velocity
  states:
    Velocity:
      run: damping
      transitions:
        - when: MotionRequested
          select: motion_selector
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
)"),
    std::runtime_error);
}

TEST(StateMachineConfigValidation, RejectsMissingParentState)
{
  EXPECT_THROW(load_config(
    R"(
teleop_conditions:
  DampingRequested:
    input_code: 1
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
    Squat:
      parent: MotionGroup
      run: damping
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
)"),
    std::runtime_error);
}

TEST(StateMachineConfigValidation, RejectsNonAbstractParentState)
{
  EXPECT_THROW(load_config(
    R"(
teleop_conditions:
  DampingRequested:
    input_code: 1
state_machine:
  initial: Damping
  states:
    Damping:
      run: damping
    MotionGroup:
      run: damping
    Squat:
      parent: MotionGroup
      run: damping
state_behaviors:
  damping:
    kind: damping
    damping:
      values: [0.0]
)"),
    std::runtime_error);
}

TEST(StateMachineConfigValidation, RejectsUnsupportedBehaviorKind)
{
  EXPECT_THROW(load_config(
    R"(
teleop_conditions:
  DampingRequested:
    input_code: 1
state_machine:
  initial: Damping
  states:
    Damping:
      run: bad_behavior
state_behaviors:
  bad_behavior:
    kind: unsupported
)"),
    std::runtime_error);
}

TEST(RootConfig, ReadsActionTransitionOptions)
{
  const auto base = root_config_with_teleop_timeouts("  timeout: 0.7\n");
  const RootConfig defaults(write_temp_config(base));
  EXPECT_FALSE(defaults.policy_action_transition().enabled);
  EXPECT_DOUBLE_EQ(defaults.policy_action_transition().duration, 0.2);
  const RootConfig enabled(write_temp_config(base +
    "\npolicy_action_transition: {enabled: true, duration: 0.15}\n"));
  EXPECT_TRUE(enabled.policy_action_transition().enabled);
  EXPECT_DOUBLE_EQ(enabled.policy_action_transition().duration, 0.15);
  const RootConfig disabled(write_temp_config(base +
    "\npolicy_action_transition: {enabled: false, duration: 0.0}\n"));
  EXPECT_FALSE(disabled.policy_action_transition().enabled);
  EXPECT_DOUBLE_EQ(disabled.policy_action_transition().duration, 0.0);
}

TEST(RootConfig, RejectsInvalidActionTransitionOptions)
{
  const auto base = root_config_with_teleop_timeouts("  timeout: 0.7\n");
  for (const auto & value : {"{enabled: invalid}", "{duration: -0.1}",
      "{duration: .nan}", "{duration: .inf}", "{duration: invalid}", "false"})
  {
    EXPECT_THROW(RootConfig(write_temp_config(base +
      "\npolicy_action_transition: " + value + "\n")), std::runtime_error);
  }
}

TEST(RootConfig, MissingAssetReportsFieldLineAndEachCandidate)
{
  const auto yaml = root_config_with_teleop_timeouts("") +
    "\npolicy_asset_roots: [missing_assets_a, missing_assets_b]\n";
  const auto path = write_temp_config(yaml);
  const RootConfig config(path);
  try {
    config.policy_behaviors();
    FAIL() << "Expected missing asset error";
  } catch (const ai_sapiens_sim2real::YamlConfigError & e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("Configuration error (root config)"), std::string::npos);
    EXPECT_NE(message.find("File: " + path.string()), std::string::npos);
    EXPECT_NE(message.find("Field: state_behaviors.velocity_policy.asset (line "),
      std::string::npos);
    EXPECT_NE(message.find("Asset directory not found: test/velocity"), std::string::npos);
    for (const auto * root : {"missing_assets_a", "missing_assets_b"}) {
      EXPECT_NE(message.find("\n    - " +
        (path.parent_path() / root / "test/velocity").string()), std::string::npos);
    }
  }
  std::filesystem::remove(path);
}

TEST(RootConfig, NestedYamlErrorKeepsTheOriginalFileAndParserLocation)
{
  const auto path = write_temp_config("broken: [\n");
  try {
    ai_sapiens_sim2real::with_yaml_file_context("outer.yaml", "outer", [&] {
        return ai_sapiens_sim2real::load_yaml_file(path, "policy config");
    });
    FAIL() << "Expected YAML syntax error";
  } catch (const ai_sapiens_sim2real::YamlConfigError & e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("File: " + path.string()), std::string::npos);
    EXPECT_NE(message.find("line"), std::string::npos);
    EXPECT_EQ(message.find("outer.yaml"), std::string::npos);
  }
  std::filesystem::remove(path);
}

TEST(StateBehaviorsConfig, RejectsDuplicatePolicyAndMimicNamesBeforeResolvingCandidates)
{
  const auto config =
    YAML::Load(
    R"(
state_behaviors:
  get_up: {kind: mimic, select_by_orientation: [front, back]}
  front: {kind: policy, asset: test/walk}
  front: {kind: mimic, asset: test/front}
  back: {kind: mimic, asset: test/back}
)");
  expect_behavior_error(config, "duplicate behavior 'front'");
}

TEST(StateBehaviorsConfig, OrientationSelectionRequiresDistinctConcreteMimics)
{
  const auto config =
    YAML::Load(
    R"(
state_behaviors:
  get_up: {kind: mimic, select_by_orientation: [front, back]}
  front: {kind: mimic, asset: test/front}
  back: {kind: mimic, asset: test/back}
  walk: {kind: policy, asset: test/walk}
)");
  ASSERT_NO_THROW(StateBehaviorsConfig::from_yaml(config, SharedControlData{}));
  const auto expect_invalid = [&](const char * selector, const char * error) {
      auto document = YAML::Clone(config);
      document["state_behaviors"]["get_up"] = YAML::Load(selector);
      expect_behavior_error(document, error);
    };
  expect_invalid("{kind: mimic, select_by_orientation: []}", "must not be empty");
  expect_invalid("{kind: mimic, select_by_orientation: front}", "must be a sequence");
  expect_invalid("{kind: mimic, select_by_orientation: [front, missing]}",
    "unknown behavior 'missing'");
  expect_invalid("{kind: mimic, select_by_orientation: [front, walk]}",
    "requires a concrete mimic, got 'walk'");
  expect_invalid("{kind: mimic, select_by_orientation: [front, front]}",
    "duplicate candidate 'front'");
  expect_invalid("{kind: mimic, select_by_orientation: [front, get_up]}",
    "requires a concrete mimic, got 'get_up'");
  expect_invalid("{kind: mimic, select_by_orientation: [front, back], asset: test/conflict}",
    "get_up.asset cannot be combined with select_by_orientation");
  expect_invalid("{kind: policy, select_by_orientation: [front, back]}", "requires kind: mimic");
  expect_invalid("{kind: mimic, select_by_orientation: [front], select_by_orientation: [back]}",
    "duplicate field 'select_by_orientation'");
}

TEST(StateMachineConfig, OrientationSelectionCannotBypassImuCheckAtStartup)
{
  const auto config =
    R"(
teleop_conditions: {DampingRequested: {input_code: 1}}
state_machine:
  initial: GetUp
  states:
    Damping: {run: damping}
    GetUp: {run: get_up}
state_behaviors:
  damping: {kind: damping, damping: {values: [1.0]}}
  get_up: {kind: mimic, select_by_orientation: [front, back]}
  front: {kind: mimic, asset: test/front}
  back: {kind: mimic, asset: test/back}
)";
  EXPECT_THROW(load_config(config), std::runtime_error);
}
