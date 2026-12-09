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
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ai_sapiens_sim2real/config/root_config.hpp"
#include "ai_sapiens_sim2real/policy/policy_entry_validator.hpp"
#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "ai_sapiens_sim2real/policy/operator_session_runtime.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/morph_core.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/sonic_core.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_runtime.hpp"
#include "ai_sapiens_sim2real/sensor_handles/latent_command_input_handle.hpp"
#include "ai_sapiens_sim2real/sensor_handles/motion_reference_input_handle.hpp"
#include "ai_sapiens_sim2real/sensor_handles/teleop_reference_input_handle.hpp"
#include "ai_sapiens_sim2real/shared_control_data.hpp"

namespace wbc_teleop_test
{

namespace core = ai_sapiens_sim2real::wbc_teleop;
using ai_sapiens_sim2real::PolicyUpdateResult;
using ai_sapiens_sim2real::TeleopSourceMode;

const std::filesystem::path kData{WBC_TELEOP_TEST_DATA_DIR};
const std::vector<std::string> kJoints{
  "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
  "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
  "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint",
  "right_ankle_roll_joint", "waist_yaw_joint", "left_shoulder_pitch_joint",
  "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
  "left_wrist_roll_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
  "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint"};

std::vector<float> floats(const YAML::Node & node) {return node.as<std::vector<float>>();}

core::Quat quat(const YAML::Node & node)
{
  const auto v = floats(node);
  return {v[0], v[1], v[2], v[3]};
}

void expect_near(const std::vector<float> & actual, const std::vector<float> & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < actual.size(); ++i) {
    EXPECT_NEAR(actual[i], expected[i], 1e-6) << "index " << i;
  }
}

std::string list(size_t n, double value)
{
  std::ostringstream out;
  out << "[";
  for (size_t i = 0; i < n; ++i) {
    out << (i ? ", " : "") << value;
  }
  out << "]";
  return out.str();
}

// K1 root config with a SONIC (203) and a MorphMimic (204) wbc_teleop state and a
// PICO source. Overrides are appended to the SONIC behavior (teleop_wbc).
std::filesystem::path write_root_config(const std::string & behavior_overrides = "")
{
  static int index = 0;
  const auto path = std::filesystem::temp_directory_path() /
    ("ai_sapiens_sim2real_wbc_teleop_test_" + std::to_string(++index) + ".yaml");
  std::ofstream file(path);
  file << "robot_joint_order:\n";
  for (const auto & joint : kJoints) {
    file << "  - " << joint << "\n";
  }
  file           << "policy_asset_roots:\n  - " << kData.string() << "\n" <<
    R"(
policy_action_transition:
  enabled: true
  duration: 0.1
teleop_input:
  plugin: test_plugin
  config: test_plugin.yaml
teleop_conditions:
  DampingRequested:
    input_code: 1
  ReadyPoseRequested:
    input_code: 2
  VelocityRequested:
    input_code: 3
  MimicRequested:
    input_code: 4
selectors:
  mimic_selector:
    table:
      203: MimicTeleop
      204: MimicTeleopMorph
authority:
  teleop_overrides_cmd_vel: true
  api_entry:
    warmup_duration: 0.0
    velocity_neutral_threshold: 0.05
    allowed_from_states: [Damping, ReadyPose, Velocity]
  default_velocity_state: Velocity
state_machine:
  initial: Damping
  damping_state: Damping
  states:
    Damping:
      run: damping
      transitions:
        - when: ReadyPoseRequested
          to: ReadyPose
    ReadyPose:
      run: ready_pose
      transitions:
        - when: DampingRequested
          to: Damping
        - when: VelocityRequested
          to: Velocity
    Velocity:
      run: velocity_policy
      transitions:
        - when: DampingRequested
          to: Damping
        - when: MimicRequested
          trigger: edge
          select: mimic_selector
    Mimic:
      abstract: true
      transitions:
        - when: DampingRequested
          to: Damping
        - when: VelocityRequested
          to: Velocity
    MimicTeleop:
      parent: Mimic
      run: teleop_wbc
    MimicTeleopMorph:
      parent: Mimic
      run: teleop_morph
teleop_sources:
  pico:
    status_topic: /test/pico/status
state_behaviors:
  damping:
    kind: damping
    damping:
      values: )"
                 << list(23,
      3.0) << R"(
  ready_pose:
    kind: posture
    duration: 0.01
    stiffness:
      values: )" << list(23, 10.0) << R"(
    damping:
      values: )" << list(23, 1.0) << R"(
    target_position:
      values: )" << list(23,
      0.0) << R"(
  velocity_policy:
    kind: policy
    policy_path: )" << path.string() << R"(
    sim2real_yaml_path: )" << path.string() <<
    R"(
  teleop_morph:
    kind: wbc_teleop
    model: morph
    asset: morph
    reference_topic: /test/human_reference
    teleop_source: pico
    policy_action_transition:
      enabled: true
      duration: 0.04

  teleop_wbc:
    kind: wbc_teleop
    model: sonic
    asset: model
    reference_topic: /test/smpl_reference
    teleop_source: pico
    policy_action_transition:
      enabled: true
      duration: 0.04
)"
                 << behavior_overrides;
  return path;
}

ai_sapiens_sim2real::WbcTeleopBehavior load_behavior(
  const std::string & overrides = "", const std::string & name = "teleop_wbc")
{
  const ai_sapiens_sim2real::RootConfig config(write_root_config(overrides));
  for (const auto & behavior : config.wbc_teleop_behaviors()) {
    if (behavior.name == name) {
      return behavior;
    }
  }
  throw std::runtime_error("no wbc_teleop behavior " + name);
}

constexpr size_t kSmplWindow =
  core::kSmplJointValues + core::kSmplRootValues + core::kSmplWristValues;

// Valid SMPL reference v1 message (POSE, live tracking).
std_msgs::msg::Float64MultiArray reference_message(double value = 0.1)
{
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(core::kReferenceHeader + kSmplWindow, value);
  const double meta[9] = {1.0, 1.7e9, 3.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.01};
  std::copy(meta, meta + 9, msg.data.begin());
  for (size_t t = 0; t < 10; ++t) {  // unit root quaternions
    const size_t root = 9 + core::kSmplJointValues + 4 * t;
    msg.data[root] = 1.0;
    msg.data[root + 1] = msg.data[root + 2] = msg.data[root + 3] = 0.0;
  }
  return msg;
}

class RuntimeFixture
{
public:
  explicit RuntimeFixture(
    const std::string & overrides = "", const std::string & name = "teleop_wbc")
  {
    data_.joint_map.controller_joint_names = kJoints;
    data_.resize(23U, 23U);
    auto behavior = load_behavior(overrides, name);
    morph_ = behavior.model == "morph";  // 24 x 7 windows
    pico_ = &data_.add_teleop_source_input("pico");
    pico_->is_status_fresh = true;
    pico_->mode = TeleopSourceMode::Idle;
    pico_->is_tracking = true;
    pico_->is_calibrated = true;
    pico_->calibration_id = 2U;
    node_ = std::make_shared<rclcpp::Node>("wbc_teleop_runtime_test");
    runtime_ = std::make_unique<ai_sapiens_sim2real::WbcTeleopRuntime>(node_, behavior, &data_);
    if (behavior.input == "latent") {
      latent_ = &data_.latent_commands.at(behavior.reference_topic);
    } else if (behavior.input == "motion") {
      motion_ = &data_.motion_references.at(behavior.reference_topic);
    } else {
      reference_ = &data_.teleop_references.at(behavior.reference_topic);
    }
  }

  // A chunk as LatentCommandInputHandle delivers it: token k holds value 0.01 * (k + 1).
  void push_latent(const std::string & checkpoint, size_t frames, double age_s = 0.0)
  {
    latent_->tokens.fill(0.0f);
    for (size_t k = 0; k < frames; ++k) {
      std::fill_n(latent_->tokens.begin() + k * core::kLatentValues, core::kLatentValues,
        0.01f * static_cast<float>(k + 1));
    }
    latent_->frames = frames;
    latent_->dt = 0.02f;
    latent_->checkpoint_key = core::checkpoint_key(checkpoint);
    ++latent_->count;
    latent_->received_at = std::chrono::steady_clock::now() -
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(age_s));
  }

  // A motion as MotionReferenceInputHandle delivers it: upright roots, every joint of
  // frame k at 0.1 * (k + 1).
  void push_motion(const std::string & id, size_t frames)
  {
    constexpr size_t width = ai_sapiens_sim2real::MotionReferenceInput::kFrameValues;
    for (size_t k = 0; k < frames; ++k) {
      std::fill_n(motion_->values.begin() + k * width, width,
        0.1f * static_cast<float>(k + 1));
      motion_->values[k * width] = 1.0f;
      std::fill_n(motion_->values.begin() + k * width + 1, 3, 0.0f);
    }
    motion_->frames = frames;
    motion_->motion_key = core::checkpoint_key(id);
    ++motion_->count;
  }

  PolicyUpdateResult tick(double seconds = 0.001)
  {
    return runtime_->update(rclcpp::Duration::from_seconds(seconds));
  }

  // A standing operator: unit quaternions everywhere, as the handle would deliver.
  void push_reference()
  {
    reference_->values.fill(0.0f);
    if (morph_) {
      reference_->size = core::kMorphWindow;
      for (size_t k = 0; k < core::kMorphWindow / 7; ++k) {reference_->values[7 * k + 3] = 1.0f;}
    } else {
      reference_->size = kSmplWindow;
      for (size_t t = 0; t < 10; ++t) {reference_->values[core::kSmplJointValues + 4 * t] = 1.0f;}
    }
    ++reference_->count;
    reference_->received_at = std::chrono::steady_clock::now();
  }

  ai_sapiens_sim2real::SharedControlData data_;
  ai_sapiens_sim2real::TeleopSourceInput * pico_{nullptr};
  ai_sapiens_sim2real::TeleopReferenceInput * reference_{nullptr};
  ai_sapiens_sim2real::LatentCommandInput * latent_{nullptr};
  ai_sapiens_sim2real::MotionReferenceInput * motion_{nullptr};
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<ai_sapiens_sim2real::WbcTeleopRuntime> runtime_;
  bool morph_{false};
};

}  // namespace wbc_teleop_test

using namespace wbc_teleop_test;  // NOLINT(build/namespaces)

TEST(SonicCore, LoadsAndValidatesTheTrainingContract)
{
  const auto contract = core::load_sonic_contract(kData / "model");
  EXPECT_EQ(contract.joint_names, kJoints);
  EXPECT_EQ(contract.checkpoint_step, 1);
  // Latent space identity: source checkpoint hash prefix and step.
  EXPECT_EQ(contract.checkpoint_id, "8d4965882e3d54d2@1");
  EXPECT_EQ(contract.smpl_selector, 2);
  EXPECT_FLOAT_EQ(contract.action_clip, 20.0f);
  EXPECT_NEAR(contract.nominal[3], 0.399302f, 1e-6);
  EXPECT_EQ(contract.isaac_to_k1[1], 3);
  EXPECT_EQ(contract.encoder_path.filename(), "model_step_1_encoder.onnx");

  const auto broken = std::filesystem::temp_directory_path() / "wbc_teleop_broken_contract";
  std::filesystem::remove_all(broken);
  std::filesystem::copy(kData / "model", broken);
  auto doc = YAML::LoadFile((broken / "training_contract.json").string());
  doc["policy_rate_hz"] = 30;
  std::ofstream(broken / "training_contract.json") << doc;
  EXPECT_THROW(core::load_sonic_contract(broken), std::runtime_error);
  EXPECT_THROW(core::load_sonic_contract(kData / "missing"), std::runtime_error);
}

TEST(SonicCore, MatchesTheGr00tNativeCore)
{
  const auto f = YAML::LoadFile((kData / "sonic_core_parity.json").string());
  const auto contract = core::load_sonic_contract(kData / "model");
  const int selector = f["selector"].as<int>();

  core::SonicHistory history(contract);
  for (const auto & step : f["history"]) {
    const auto q = floats(step["q"]), v = floats(step["v"]), gyro = floats(step["gyro"]);
    std::vector<float> out(core::kSonicProprioception);
    history.append(q.data(), v.data(), gyro.data(), quat(step["quat"]), out.data());
    expect_near(out, floats(step["output"]));
    history.set_last_action(floats(step["action"]).data(), true);
  }

  const auto s = f["smpl"];
  const auto joints = floats(s["joints"]), roots = floats(s["roots"]), wrists = floats(s["wrists"]);
  std::vector<float> encoder(core::kSonicEncoderInput);
  core::build_smpl_encoder_input(joints.data(), roots.data(), wrists.data(), quat(s["robot"]),
    selector, encoder.data());
  expect_near(encoder, floats(s["encoder"]));
  core::build_idle_encoder_input(contract, quat(s["robot"]), encoder.data());
  expect_near(encoder, floats(s["idle_encoder"]));

  // The heading offset is captured on the first POSE step and reused after.
  core::SonicHeadingAlignment heading;
  std::vector<float> aligned(core::kSmplRootValues);
  heading.align(joints.data(), roots.data(), wrists.data(), quat(f["align"]["robot_first"]),
    selector, aligned.data(), encoder.data());
  expect_near(encoder, floats(f["align"]["encoder_first"]));
  heading.align(joints.data(), roots.data(), wrists.data(), quat(f["align"]["robot_second"]),
    selector, aligned.data(), encoder.data());
  expect_near(encoder, floats(f["align"]["encoder_second"]));

  const auto d = f["decode"];
  std::vector<float> action(23), target(23);
  core::decode_sonic_action(contract, floats(d["raw"]).data(), d["ramp"].as<double>(),
    action.data(), target.data());
  expect_near(action, floats(d["action"]));
  expect_near(target, floats(d["target"]));
}

TEST(WbcTeleopConfig, ResolvesAssetsAndRejectsBadSettings)
{
  const auto behavior = load_behavior();
  EXPECT_EQ(behavior.model_dir, kData / "model");
  EXPECT_TRUE(behavior.available);
  EXPECT_EQ(behavior.teleop_source, "pico");
  EXPECT_EQ(behavior.on_loss, "Velocity");
  EXPECT_DOUBLE_EQ(behavior.ramp_seconds, 1.5);
  // Deployment defaults: 2 s mode blend, slew and effort checks on, sim2real entry.
  EXPECT_DOUBLE_EQ(behavior.mode_transition_seconds, 2.0);
  EXPECT_TRUE(behavior.enforce_slew_limits);
  EXPECT_TRUE(behavior.enforce_effort_limit);
  EXPECT_EQ(behavior.startup, "transition");
  const auto deployed = load_behavior(
    "    ramp_seconds: 0.0\n    enforce_slew_limits: false\n    enforce_effort_limit: false\n"
    "    startup: initial_offset\n    startup_seconds: 2.5\n");
  EXPECT_DOUBLE_EQ(deployed.ramp_seconds, 0.0);
  EXPECT_FALSE(deployed.enforce_slew_limits);
  EXPECT_FALSE(deployed.enforce_effort_limit);
  EXPECT_EQ(deployed.startup, "initial_offset");
  EXPECT_DOUBLE_EQ(deployed.startup_seconds, 2.5);
  EXPECT_EQ(behavior.slew_rates.size(), 23U);

  const auto missing = [](const std::string & extra) {
      auto path = write_root_config(extra);
      auto doc = YAML::LoadFile(path.string());
      doc["state_behaviors"]["teleop_wbc"]["asset"] = "not_installed";
      std::ofstream(path) << doc;
      return path;
    };
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{missing("")}, std::exception);
  const ai_sapiens_sim2real::RootConfig optional(missing("    optional: true\n"));
  for (const auto & b : optional.wbc_teleop_behaviors()) {
    EXPECT_EQ(b.available, b.name != "teleop_wbc") << b.name;  // only teleop_wbc is missing
  }

  const auto morph = load_behavior("", "teleop_morph");
  EXPECT_EQ(morph.model, "morph");
  EXPECT_EQ(morph.model_dir, kData / "morph");
  EXPECT_EQ(core::reference_values_for_model(morph.model), core::kMorphWindow);
  EXPECT_EQ(core::reference_values_for_model("sonic"), kSmplWindow);

  // One reference topic carries one window layout.
  auto shared = write_root_config();
  auto shared_doc = YAML::LoadFile(shared.string());
  shared_doc["state_behaviors"]["teleop_morph"]["reference_topic"] = "/test/smpl_reference";
  std::ofstream(shared) << shared_doc;
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{shared}, std::exception);

  for (const auto & bad : {std::string("    slew_rates: [1.0, 2.0]\n"),
      std::string("    ramp_seconds: -1.0\n"), std::string("    startup: smooth\n")})
  {
    EXPECT_THROW(ai_sapiens_sim2real::RootConfig{write_root_config(bad)}, std::exception) << bad;
  }
  for (const auto & [key, value] : {std::pair<std::string, std::string>{"model", "mlp"},
      {"teleop_source", "vive"}})
  {
    auto path = write_root_config();
    auto doc = YAML::LoadFile(path.string());
    doc["state_behaviors"]["teleop_wbc"][key] = value;
    std::ofstream(path) << doc;
    EXPECT_THROW(ai_sapiens_sim2real::RootConfig{path}, std::exception) << key;
  }
}

TEST(WbcTeleopEntry, RejectsEntryWhileTheRobotMoves)
{
  using ai_sapiens_sim2real::EntryRejection;
  const ai_sapiens_sim2real::PolicyEntryValidator validator(
    {}, {{"teleop_wbc", ai_sapiens_sim2real::EntryMotionLimits{1.0f, 0.3f, 0.1f}}});
  ai_sapiens_sim2real::StateBehavior behavior;
  behavior.kind = ai_sapiens_sim2real::BehaviorKind::Policy;
  behavior.mimic = true;
  behavior.wbc_teleop = true;
  behavior.policy_name = "teleop_wbc";
  ai_sapiens_sim2real::TeleopSourceInput pico;
  pico.is_status_fresh = pico.is_tracking = pico.is_calibrated = true;
  pico.mode = ai_sapiens_sim2real::TeleopSourceMode::Idle;
  const ai_sapiens_sim2real::PolicyEntryValidator::TeleopGates gates{{"teleop_wbc", &pico}};
  const Eigen::Quaternionf level = Eigen::Quaternionf::Identity();
  using Motion = ai_sapiens_sim2real::EntryMotion;
  EXPECT_TRUE(validator.evaluate(behavior, level, true, gates, Motion{0.4f, 0.1f, 0.0f}).allowed());
  for (const auto & moving : {Motion{2.5f, 0.1f, 0.0f}, Motion{0.4f, 0.5f, 0.0f},
      Motion{0.4f, 0.1f, 0.6f}})
  {
    const auto result = validator.evaluate(behavior, level, true, gates, moving);
    EXPECT_EQ(result.reason, EntryRejection::TeleopRobotMoving);
    EXPECT_FLOAT_EQ(result.motion_limits.joint_speed, 1.0f);
  }
  // The operator device is still checked first.
  pico.is_status_fresh = false;
  EXPECT_EQ(validator.evaluate(behavior, level, true, gates, Motion{2.5f, 0.0f, 0.0f}).reason,
    EntryRejection::TeleopSourceStale);
}

TEST(WbcTeleopEntry, RequiresTheOperatorSessionAndAModel)
{
  using ai_sapiens_sim2real::EntryRejection;
  const ai_sapiens_sim2real::PolicyEntryValidator validator({});
  ai_sapiens_sim2real::StateBehavior behavior;
  behavior.kind = ai_sapiens_sim2real::BehaviorKind::Policy;
  behavior.mimic = true;
  behavior.wbc_teleop = true;
  behavior.policy_name = "teleop_wbc";
  const Eigen::Quaternionf level = Eigen::Quaternionf::Identity();
  ai_sapiens_sim2real::TeleopSourceInput pico;
  ai_sapiens_sim2real::PolicyEntryValidator::TeleopGates gates;

  EXPECT_EQ(validator.evaluate(behavior, level, true, gates).reason,
    EntryRejection::TeleopModelUnavailable);
  gates["teleop_wbc"] = &pico;
  EXPECT_EQ(validator.evaluate(behavior, level, true, gates).reason,
    EntryRejection::TeleopSourceStale);
  pico.is_status_fresh = pico.is_tracking = pico.is_calibrated = true;
  // Resuming in POSE (back from Velocity, operator still driving) is allowed.
  pico.mode = TeleopSourceMode::Pose;
  EXPECT_TRUE(validator.evaluate(behavior, level, true, gates).allowed());
  pico.mode = TeleopSourceMode::Idle;
  EXPECT_TRUE(validator.evaluate(behavior, level, true, gates).allowed());
  EXPECT_EQ(validator.evaluate(behavior, level, false, gates).reason,
    EntryRejection::ImuUnusable);
  // pose_switch: the operator's POSE is the switch, IDLE waits for it.
  pico.pose_switch = true;
  EXPECT_EQ(validator.evaluate(behavior, level, true, gates).reason,
    EntryRejection::TeleopSourceNotPose);
  pico.mode = TeleopSourceMode::Pose;
  EXPECT_TRUE(validator.evaluate(behavior, level, true, gates).allowed());
  ai_sapiens_sim2real::PolicyEntryValidator::MotionLimits limits;
  limits["teleop_wbc"] = {};
  ai_sapiens_sim2real::EntryMotion walking;
  walking.fastest_joint_speed = 2.0f;
  EXPECT_EQ(ai_sapiens_sim2real::PolicyEntryValidator({}, limits).evaluate(
      behavior, level, true, gates, walking).reason, EntryRejection::TeleopRobotMoving);
}

TEST(WbcTeleopRuntime, RunsThePolicyAtFiftyHertzWithRampAndModeCrossfade)
{
  RuntimeFixture fixture;
  const auto contract = core::load_sonic_contract(kData / "model");
  fixture.runtime_->enter();
  // The entry tick runs a policy step; the next 19 ms hold its target.
  ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  for (int i = 0; i < 18; ++i) {
    EXPECT_EQ(fixture.tick(), PolicyUpdateResult::Skipped);
  }
  EXPECT_EQ(fixture.runtime_->controlled_joints().size(), 23U);
  EXPECT_FLOAT_EQ(fixture.runtime_->target_command().stiffness[0], contract.kp[0]);

  // Stub decoder: raw action = the first 23 encoder inputs (idle: 0, 1, 0, 0, nominal...).
  // Every target stays within its slew limit of the measured (zero) posture.
  for (size_t j = 0; j < 23; ++j) {
    EXPECT_LE(std::abs(fixture.runtime_->target_command().position[j]), 8.0f * 0.02f + 1e-6f);
  }

  // POSE needs a reference received after the operator asked for POSE.
  fixture.pico_->mode = TeleopSourceMode::Pose;
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.runtime_->flush_diagnostics();
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());
}

TEST(WbcTeleopRuntime, HoldsPoseThroughAShortReferenceGap)
{
  // In POSE a gap shorter than reference_hold_seconds (1 s) keeps POSE on the last
  // window; a longer one falls back to the stand. The robot log showed 0.3-0.7 s
  // gaps flipping IDLE <-> POSE, each restarting the 2 s transition.
  RuntimeFixture fixture;
  fixture.runtime_->enter();
  ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  fixture.pico_->mode = TeleopSourceMode::Pose;  // A+X; POSE uses references after it
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  auto log = testing::internal::GetCapturedStderr();
  ASSERT_NE(log.find("reference mode -> POSE"), std::string::npos) << log;

  fixture.reference_->received_at -= std::chrono::milliseconds(600);  // a 0.6 s gap
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  }
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  log = testing::internal::GetCapturedStderr();
  EXPECT_EQ(log.find("reference mode -> IDLE"), std::string::npos) << log;

  fixture.reference_->received_at -= std::chrono::milliseconds(800);  // 1.4 s: the stand
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("reference mode -> IDLE"), std::string::npos) << log;
}

TEST(WbcTeleopRuntime, EndOfTheOperatorSessionRequestsOnLoss)
{
  for (const auto & end : {0, 1, 2}) {
    RuntimeFixture fixture;
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    if (end == 0) {fixture.pico_->is_status_fresh = false;}
    if (end == 1) {
      fixture.pico_->mode = TeleopSourceMode::Off;
      fixture.pico_->is_calibrated = false;
    }
    if (end == 2) {fixture.pico_->calibration_id = 3U;}
    EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetUnavailable);
    EXPECT_EQ(fixture.data_.requests.state_name, "Velocity");
  }
  {
    // Base tilt is the mode controller's mimic failsafe, not a runtime check.
    RuntimeFixture fixture;
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    fixture.data_.sensors.projected_gravity = {0.0f, std::sin(0.9f), -std::cos(0.9f)};
    EXPECT_NE(fixture.tick(), PolicyUpdateResult::TargetUnavailable);
    EXPECT_FALSE(fixture.data_.requests.action_limit_exceeded);
  }
  {
    // A policy step that throws (here a non-finite joint position) hands the robot
    // to on_loss instead of spending the action-fault budget on Damping.
    RuntimeFixture fixture;
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    fixture.data_.sensors.joint_pos[0] = std::numeric_limits<float>::quiet_NaN();
    fixture.data_.requests.state_name.clear();
    for (int i = 0; i < 8; ++i) {
      EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetUnavailable);
    }
    EXPECT_EQ(fixture.data_.requests.state_name, "Velocity");
    EXPECT_FALSE(fixture.data_.requests.action_limit_exceeded);
  }
  // Tracking loss alone is not an exit (the relay drops POSE to IDLE).
  RuntimeFixture fixture;
  fixture.runtime_->enter();
  fixture.pico_->is_tracking = false;
  EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());
  // pose_switch: leaving POSE (A+X, or the relay's drop to IDLE) ends the state.
  fixture.pico_->pose_switch = true;
  fixture.pico_->mode = TeleopSourceMode::Idle;
  EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(fixture.data_.requests.state_name, "Velocity");
}

TEST(TeleopReferenceInputHandle, AcceptsOnlyLivePoseReferences)
{
  ai_sapiens_sim2real::TeleopReferenceInput slot;
  auto node = std::make_shared<rclcpp::Node>("teleop_reference_handle_test");
  ai_sapiens_sim2real::TeleopReferenceInputHandle handle(
    node, &slot, "/test/smpl_reference", kSmplWindow);
  const rclcpp::Time now = node->now();

  auto msg = reference_message(0.25);
  EXPECT_EQ(handle.on_reference(msg), nullptr);
  handle.update(now);
  EXPECT_EQ(slot.count, 1U);
  EXPECT_EQ(slot.size, kSmplWindow);
  EXPECT_FLOAT_EQ(slot.values[0], 0.25f);
  EXPECT_FLOAT_EQ(slot.values[core::kSmplJointValues], 1.0f);

  auto short_msg = msg;
  short_msg.data.pop_back();
  EXPECT_NE(handle.on_reference(short_msg), nullptr);
  auto idle = msg;
  idle.data[3] = 2.0;  // stream mode PLANNER
  EXPECT_NE(handle.on_reference(idle), nullptr);
  auto frozen = msg;
  frozen.data[7] = 1.0;
  EXPECT_NE(handle.on_reference(frozen), nullptr);
  auto nan = msg;
  nan.data[100] = std::nan("");
  EXPECT_NE(handle.on_reference(nan), nullptr);
  handle.update(now);
  EXPECT_EQ(slot.count, 1U);

  // human_reference (MorphMimic): same metadata, 1680-value window.
  ai_sapiens_sim2real::TeleopReferenceInput human_slot;
  ai_sapiens_sim2real::TeleopReferenceInputHandle human(
    node, &human_slot, "/test/human_reference", core::kMorphWindow);
  EXPECT_NE(human.on_reference(msg), nullptr);  // an SMPL-sized message
  auto human_msg = msg;
  human_msg.data.resize(core::kReferenceHeader + core::kMorphWindow, 0.5);
  EXPECT_EQ(human.on_reference(human_msg), nullptr);
  human.update(now);
  EXPECT_EQ(human_slot.size, core::kMorphWindow);
  EXPECT_FLOAT_EQ(human_slot.values[core::kMorphWindow - 1], 0.5f);
}

TEST(MorphCore, LoadsAndValidatesTheNativeRelease)
{
  const auto contract = core::load_morph_contract(kData / "morph");
  EXPECT_EQ(contract.joints.joint_names, kJoints);
  EXPECT_EQ(contract.epoch, 18);
  EXPECT_FLOAT_EQ(contract.joints.kp[0], 76.5f);
  EXPECT_FLOAT_EQ(contract.joints.effort_limit[5], 47.277f);
  EXPECT_EQ(contract.perm[13], -1);
  EXPECT_EQ(contract.perm[15], 13);
  EXPECT_EQ(contract.parents.size(), 2U);
  EXPECT_EQ(contract.fk_joints.size(), 1U);
  EXPECT_EQ(contract.model_path.filename(), "human_packed.onnx");

  const auto broken = std::filesystem::temp_directory_path() / "wbc_teleop_broken_morph";
  const auto copy = [&]() {
      std::filesystem::remove_all(broken);
      std::filesystem::copy(kData / "morph", broken);
    };
  // Any byte changed in a frozen file fails its manifest checksum.
  copy();
  std::ofstream(broken / "model_constants.h", std::ios::app) << "\n";
  EXPECT_THROW(core::load_morph_contract(broken), std::runtime_error);
  copy();
  auto manifest = YAML::LoadFile((broken / "manifest.json").string());
  manifest["packed_input"][0][1] = 900;
  std::ofstream(broken / "manifest.json") << manifest;
  EXPECT_THROW(core::load_morph_contract(broken), std::runtime_error);
  copy();
  std::filesystem::remove(broken / "human_packed.onnx");
  EXPECT_THROW(core::load_morph_contract(broken), std::runtime_error);
  EXPECT_THROW(core::load_morph_contract(kData / "missing"), std::runtime_error);
}

TEST(MorphCore, MatchesTheMorphMimicNativeEngine)
{
  // Recorded PolicyEngine::step: IDLE, IDLE, POSE (new epoch), POSE, IDLE, POSE.
  const auto f = YAML::LoadFile((kData / "morph_core_parity.json").string());
  const auto contract = core::load_morph_contract(kData / "morph");
  core::MorphCore morph(contract);
  morph.reset();
  std::vector<float> packed(core::kMorphPackedInput), target(23);
  for (const auto & step : f["steps"]) {
    core::RobotState robot;
    const auto q = floats(step["q"]), v = floats(step["v"]), gyro = floats(step["gyro"]);
    std::copy(q.begin(), q.end(), robot.q.begin());
    std::copy(v.begin(), v.end(), robot.v.begin());
    std::copy(gyro.begin(), gyro.end(), robot.gyro.begin());
    robot.orientation = quat(step["quat"]);
    const bool pose = step["mode"].as<int>() == 1;
    const auto window = floats(step["window"]);
    morph.build_input(robot, pose ? core::ReferenceMode::Pose : core::ReferenceMode::Idle,
      pose ? window.data() : nullptr, packed.data());
    expect_near(packed, floats(step["packed"]));
    morph.decode(floats(step["raw"]).data(), step["ramp"].as<double>(), target.data());
    expect_near(target, floats(step["target"]));
  }
  // Non-finite operator data is a policy fault, never a target.
  core::RobotState robot;
  std::vector<float> bad(core::kMorphWindow, 0.0f);
  bad[0] = std::nanf("");
  EXPECT_THROW(morph.build_input(robot, core::ReferenceMode::Pose, bad.data(), packed.data()),
    std::invalid_argument);
}

TEST(MorphCore, LateWindowIsShiftedOntoItsNewestFrame)
{
  // One 20 ms frame per 20 ms of capture age, rounded, at most nine.
  EXPECT_EQ(core::morph_late_frames(0.0), 0U);
  EXPECT_EQ(core::morph_late_frames(0.009), 0U);
  EXPECT_EQ(core::morph_late_frames(0.011), 1U);
  EXPECT_EQ(core::morph_late_frames(0.06), 3U);
  EXPECT_EQ(core::morph_late_frames(1.0), 9U);

  // Frame f holds the value f: three frames late = frames 3..9, the newest repeated.
  std::vector<float> window(core::kMorphWindow), shifted(core::kMorphWindow);
  for (size_t k = 0; k < window.size(); ++k) {
    window[k] = static_cast<float>(k / core::kMorphHumanFrame);
  }
  core::shift_morph_window(window.data(), 3U, shifted.data());
  const float expected[] = {3, 4, 5, 6, 7, 8, 9, 9, 9, 9};
  for (size_t f = 0; f < core::kMorphHistoryFrames; ++f) {
    EXPECT_EQ(shifted[f * core::kMorphHumanFrame], expected[f]);
    EXPECT_EQ(shifted[(f + 1) * core::kMorphHumanFrame - 1], expected[f]);
  }
}

TEST(WbcTeleopRuntime, RunsMorphMimicWithTheSameSessionAndTargetChecks)
{
  RuntimeFixture fixture("", "teleop_morph");
  const auto contract = core::load_morph_contract(kData / "morph");
  fixture.runtime_->enter();
  ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  for (int i = 0; i < 18; ++i) {
    EXPECT_EQ(fixture.tick(), PolicyUpdateResult::Skipped);
  }
  EXPECT_FLOAT_EQ(fixture.runtime_->target_command().stiffness[0], contract.joints.kp[0]);
  EXPECT_FLOAT_EQ(fixture.runtime_->target_command().damping[0], contract.joints.kd[0]);
  for (size_t j = 0; j < 23; ++j) {
    EXPECT_LE(std::abs(fixture.runtime_->target_command().position[j]), 8.0f * 0.02f + 1e-6f);
  }

  fixture.pico_->mode = TeleopSourceMode::Pose;
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.runtime_->flush_diagnostics();
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());

  // A window of the wrong layout is a policy fault (held target, then damping).
  fixture.reference_->size = kSmplWindow;
  ++fixture.reference_->count;
  fixture.reference_->received_at = std::chrono::steady_clock::now();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetUnavailable);

  // The operator session ends a MorphMimic state like any other.
  fixture.pico_->mode = TeleopSourceMode::Off;
  fixture.pico_->is_calibrated = false;
  EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(fixture.data_.requests.state_name, "Velocity");
}

TEST(WbcTeleopRuntime, EntryInPoseHoldsTheStandBeforeFollowingTheOperator)
{
  // Velocity -> teleop again with the relay still in POSE: the model's stand runs
  // for pose_entry_hold_seconds (5 steps here), then the next reference drives POSE.
  RuntimeFixture fixture("    pose_entry_hold_seconds: 0.1\n");
  fixture.pico_->mode = TeleopSourceMode::Pose;
  fixture.push_reference();  // received before entry: never used
  fixture.runtime_->enter();
  EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  for (int i = 0; i < 4; ++i) {
    fixture.push_reference();  // during the hold: the stand still runs
    EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  }
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("entered while the operator is in POSE: the model's stand for 0.1 s"),
    std::string::npos) << log;
  EXPECT_EQ(log.find("reference mode -> POSE"), std::string::npos) << log;

  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);  // hold over, no new reference
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("reference mode -> POSE"), std::string::npos) << log;
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());
}

TEST(WbcTeleopRuntime, AxDuringTheStandHoldDecidesWhatFollowsIt)
{
  // Entered in POSE, the operator presses A+X during the hold: the relay is in IDLE
  // when the hold ends, so the robot stays on the stand (no POSE without A+X again).
  RuntimeFixture fixture("    pose_entry_hold_seconds: 0.1\n");
  fixture.pico_->mode = TeleopSourceMode::Pose;
  fixture.runtime_->enter();
  EXPECT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  fixture.pico_->mode = TeleopSourceMode::Idle;  // A+X during the hold
  for (int i = 0; i < 8; ++i) {
    fixture.push_reference();
    EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  }
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("operator in IDLE during the stand hold"), std::string::npos) << log;
  EXPECT_EQ(log.find("reference mode -> POSE"), std::string::npos) << log;

  fixture.pico_->mode = TeleopSourceMode::Pose;  // A+X again, after the hold
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  fixture.push_reference();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("reference mode -> POSE"), std::string::npos) << log;
}

TEST(WbcTeleopRuntime, RunsWithAnInitialOffsetModeTransition)
{
  // SONIC with mode_transition: initial_offset (GEAR-SONIC on K1): IDLE -> POSE runs the
  // live target plus a decaying offset (the E2E checks the balance it keeps).
  RuntimeFixture fixture("    mode_transition: initial_offset\n");
  fixture.runtime_->enter();
  ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  fixture.pico_->mode = TeleopSourceMode::Pose;
  for (int i = 0; i < 5; ++i) {
    fixture.push_reference();
    EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
  }
  testing::internal::CaptureStderr();
  fixture.runtime_->flush_diagnostics();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("reference mode -> POSE"), std::string::npos) << log;
}

TEST(WbcTeleopConfig, RejectsAnUnknownModeTransition)
{
  EXPECT_THROW(RuntimeFixture("    mode_transition: snap\n"), std::runtime_error);
}

TEST(WbcTeleopRuntime, AppliesEachDeploymentsTargetChecks)
{
  // Slew and effort checks off (GEAR-SONIC deployment): a far measured
  // posture neither limits the step nor rejects the target.
  {
    RuntimeFixture fixture("    enforce_slew_limits: false\n    enforce_effort_limit: false\n");
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    for (auto & q : fixture.data_.sensors.joint_pos) {
      q = 2.5f;
    }
    for (int i = 0; i < 5; ++i) {
      EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
    }
    EXPECT_FALSE(fixture.data_.requests.action_limit_exceeded);
  }
  // Effort check on (MorphMimic deployment): the same posture is rejected, then damped.
  {
    RuntimeFixture fixture("    enforce_slew_limits: false\n");
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    for (auto & q : fixture.data_.sensors.joint_pos) {
      q = 2.5f;
    }
    for (int i = 0; i < 8; ++i) {
      static_cast<void>(fixture.tick(0.02));
    }
    EXPECT_TRUE(fixture.data_.requests.action_limit_exceeded);
  }
  // initial_offset startup: the first target is the measured entry posture, the
  // policy target is reached over startup_seconds.
  {
    RuntimeFixture fixture(
      "    enforce_slew_limits: false\n    startup: initial_offset\n    startup_seconds: 1.0\n");
    for (auto & q : fixture.data_.sensors.joint_pos) {
      q = 0.3f;
    }
    fixture.runtime_->enter();
    ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
    const auto first = fixture.runtime_->target_command().position;
    for (int i = 0; i < 60; ++i) {
      static_cast<void>(fixture.tick(0.02));
    }
    const auto settled = fixture.runtime_->target_command().position;
    // The measured posture as the joint range allows it (right shoulder roll <= 0).
    const auto contract = core::load_sonic_contract(kData / "model");
    float first_error = 0.0f, settled_offset = 0.0f;
    for (size_t j = 0; j < 23; ++j) {
      const float entry = std::clamp(0.3f, contract.position_lower[j], contract.position_upper[j]);
      first_error = std::max(first_error, std::abs(first[j] - entry));
      settled_offset = std::max(settled_offset, std::abs(settled[j] - entry));
    }
    EXPECT_LT(first_error, 0.05f);     // starts at the measured posture
    EXPECT_GT(settled_offset, 0.05f);  // then follows the policy target
  }
}

// A latent state (VLA input) next to the operator states, on its own topic.
const char * kLatentState =
  "  teleop_latent:\n"
  "    kind: wbc_teleop\n"
  "    model: sonic\n"
  "    input: latent\n"
  "    asset: model\n"
  "    reference_topic: /test/latent_command\n"
  "    latent_topic: /test/latent\n"
  "    policy_action_transition:\n"
  "      enabled: true\n"
  "      duration: 0.04\n";

TEST(WbcTeleopLatent, ConfigNeedsASonicModelAndNoOperatorDevice)
{
  const auto latent = load_behavior(kLatentState, "teleop_latent");
  EXPECT_EQ(latent.input, "latent");
  EXPECT_TRUE(latent.teleop_source.empty());
  EXPECT_EQ(latent.latent_topic, "/test/latent");
  EXPECT_EQ(load_behavior().latent_topic, "/ai_sapiens/wbc/latent");  // operator default
  EXPECT_EQ(load_behavior().input, "operator");

  const auto variant = [](const std::string & key, const std::string & value) {
      auto path = write_root_config(kLatentState);
      auto doc = YAML::LoadFile(path.string());
      if (value.empty()) {
        doc["state_behaviors"]["teleop_latent"].remove(key);
      } else {
        doc["state_behaviors"]["teleop_latent"][key] = value;
      }
      std::ofstream(path) << doc;
      return path;
    };
  // MorphMimic has no exposed latent; inputs are operator, latent or motion; one topic,
  // one input.
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{variant("model", "morph")}, std::exception);
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{variant("input", "keyboard")}, std::exception);
  EXPECT_THROW(
    ai_sapiens_sim2real::RootConfig{variant("reference_topic", "/test/smpl_reference")},
    std::exception);
  // An operator state still needs its device.
  auto path = write_root_config();
  auto doc = YAML::LoadFile(path.string());
  doc["state_behaviors"]["teleop_wbc"].remove("teleop_source");
  std::ofstream(path) << doc;
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{path}, std::exception);

  // The entry gate: a null device gate with a loaded model admits the state.
  ai_sapiens_sim2real::StateBehavior behavior;
  behavior.kind = ai_sapiens_sim2real::BehaviorKind::Policy;
  behavior.wbc_teleop = true;
  behavior.policy_name = "teleop_latent";
  const ai_sapiens_sim2real::PolicyEntryValidator validator({});
  std::unordered_map<std::string, const ai_sapiens_sim2real::TeleopSourceInput *> gates{
    {"teleop_latent", nullptr}};
  EXPECT_EQ(validator.evaluate(behavior, Eigen::Quaternionf::Identity(), true, gates).reason,
    ai_sapiens_sim2real::EntryRejection::None);
}

TEST(LatentCommandInputHandle, AcceptsOnlyWellFormedChunks)
{
  ai_sapiens_sim2real::LatentCommandInput slot;
  auto node = std::make_shared<rclcpp::Node>("latent_command_handle_test");
  ai_sapiens_sim2real::LatentCommandInputHandle handle(node, &slot, "/test/latent_handle");
  ai_sapiens_interfaces::msg::WbcLatentCommand good;
  good.checkpoint = "8d4965882e3d54d2@1";
  good.token_dim = 64;
  good.dt = 0.02f;
  good.tokens.assign(3 * 64, 0.25f);
  good.tokens[64] = -0.5f;
  EXPECT_EQ(handle.on_command(good), nullptr);
  handle.update(rclcpp::Time{});
  EXPECT_EQ(slot.count, 1U);
  EXPECT_EQ(slot.frames, 3U);
  EXPECT_FLOAT_EQ(slot.tokens[64], -0.5f);
  EXPECT_EQ(slot.checkpoint_key, core::checkpoint_key(good.checkpoint));

  auto bad = good;
  bad.token_dim = 32;
  EXPECT_NE(handle.on_command(bad), nullptr);
  bad = good;
  bad.tokens.resize(100);  // not whole tokens
  EXPECT_NE(handle.on_command(bad), nullptr);
  bad = good;
  bad.tokens.assign(65 * 64, 0.0f);  // more than 64 frames
  EXPECT_NE(handle.on_command(bad), nullptr);
  bad = good;
  bad.dt = 0.0f;
  EXPECT_NE(handle.on_command(bad), nullptr);
  bad = good;
  bad.tokens[5] = std::nanf("");
  EXPECT_NE(handle.on_command(bad), nullptr);
  bad = good;
  bad.checkpoint.clear();
  EXPECT_NE(handle.on_command(bad), nullptr);
  handle.update(rclcpp::Time{});
  EXPECT_EQ(slot.count, 1U);  // only the good chunk
}

TEST(WbcTeleopLatent, DrivesTheDecoderWithExternalTokensAndPublishesTheLatent)
{
  RuntimeFixture fixture(kLatentState, "teleop_latent");
  std::vector<ai_sapiens_interfaces::msg::WbcLatent> received;
  auto subscription = fixture.node_->create_subscription<ai_sapiens_interfaces::msg::WbcLatent>(
    "/test/latent", rclcpp::QoS(50),
    [&received](const ai_sapiens_interfaces::msg::WbcLatent & msg) {received.push_back(msg);});
  const std::string checkpoint = "8d4965882e3d54d2@1";
  const auto step = [&fixture](double seconds) {
      EXPECT_EQ(fixture.tick(seconds), PolicyUpdateResult::TargetReady);
    };

  fixture.runtime_->enter();
  step(0.001);                                   // 1: no tokens yet: IDLE (the stand)
  fixture.push_latent(checkpoint, 3);
  step(0.02);                                    // 2: LATENT, token 0 (0.01)
  fixture.latent_->received_at -= std::chrono::milliseconds(25);
  step(0.02);                                    // 3: 25 ms later: token 1 (0.02)
  fixture.latent_->received_at -= std::chrono::milliseconds(100);
  step(0.02);                                    // 4: past the chunk, last token held (0.03)
  fixture.latent_->received_at -= std::chrono::seconds(1);
  step(0.02);                                    // 5: past reference_timeout: IDLE
  fixture.push_latent("0000000000000000@1", 3);  // another checkpoint's tokens
  step(0.02);                                    // 6: ignored: IDLE
  fixture.runtime_->flush_diagnostics();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (received.size() < 6U && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(fixture.node_);
  }
  ASSERT_EQ(received.size(), 6U);
  const std::vector<std::string> modes{"IDLE", "LATENT", "LATENT", "LATENT", "IDLE", "IDLE"};
  const std::vector<float> tokens{0.0f, 0.01f, 0.02f, 0.03f, 0.0f, 0.0f};
  for (size_t i = 0; i < received.size(); ++i) {
    const auto & msg = received[i];
    EXPECT_EQ(msg.sequence, i + 1);
    EXPECT_EQ(msg.mode, modes[i]) << i;
    EXPECT_EQ(msg.state, "teleop_latent");
    EXPECT_EQ(msg.checkpoint, checkpoint);
    ASSERT_EQ(msg.token.size(), 64U);
    if (modes[i] == "LATENT") {
      // The decoder ran on the commanded token, not on the encoder.
      for (const float v : msg.token) {
        EXPECT_FLOAT_EQ(v, tokens[i]) << i;
      }
    }
  }
  // IDLE tokens are the encoder's stand (stub encoder: its first inputs), not a command.
  EXPECT_EQ(received[0].token, received[4].token);
  EXPECT_NE(received[0].token, received[1].token);
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());  // no device: no session loss
}

// A motion state (Motion Mamba input) on its own topic.
const char * kMotionState =
  "  teleop_motion:\n"
  "    kind: wbc_teleop\n"
  "    model: sonic\n"
  "    input: motion\n"
  "    asset: model\n"
  "    reference_topic: /test/motion_reference\n"
  "    latent_topic: /test/motion_latent\n"
  "    reference_timeout: 0.04\n"
  "    policy_action_transition:\n"
  "      enabled: true\n"
  "      duration: 0.04\n";

TEST(SonicCore, RobotEncoderInputHoldsTheMotionWindowAndMatchesTheIdleStand)
{
  const auto contract = core::load_sonic_contract(kData / "model");
  // Yaw 0.7 then pitch 0.2: the stand at the robot's heading, seen from a tilted robot.
  const core::Quat robot{std::cos(0.35) * std::cos(0.1), -std::sin(0.35) * std::sin(0.1),
    std::cos(0.35) * std::sin(0.1), std::sin(0.35) * std::cos(0.1)};
  std::vector<float> q(230), v(230, 0.0f), roots(40, 0.0f);
  std::vector<float> idle(core::kSonicEncoderInput), built(core::kSonicEncoderInput);
  for (size_t t = 0; t < 10; ++t) {
    std::copy(contract.nominal.begin(), contract.nominal.end(), q.begin() + t * 23);
    roots[4 * t] = static_cast<float>(std::cos(0.35));
    roots[4 * t + 3] = static_cast<float>(std::sin(0.35));
  }
  core::build_idle_encoder_input(contract, robot, idle.data());
  core::build_robot_encoder_input(
    contract, q.data(), v.data(), roots.data(), robot, built.data());
  for (size_t i = 0; i < built.size(); ++i) {
    ASSERT_NEAR(built[i], idle[i], 1e-5) << i;
  }

  // Positions and velocities land frame-major in Isaac order; nothing else is written.
  for (size_t i = 0; i < q.size(); ++i) {
    q[i] = 0.01f * static_cast<float>(i);
    v[i] = -q[i];
  }
  core::build_robot_encoder_input(
    contract, q.data(), v.data(), roots.data(), robot, built.data());
  EXPECT_FLOAT_EQ(built[0], 0.0f);
  EXPECT_FLOAT_EQ(built[1], 1.0f);
  for (size_t t = 0; t < 10; ++t) {
    for (size_t j = 0; j < 23; ++j) {
      const float expected = q[t * 23 + static_cast<size_t>(contract.k1_to_isaac[j])];
      EXPECT_FLOAT_EQ(built[4 + t * 23 + j], expected);
      EXPECT_FLOAT_EQ(built[234 + t * 23 + j], -expected);
    }
  }
  for (size_t i = 464; i < built.size(); ++i) {
    if (i < 470 || i >= 530) {
      EXPECT_FLOAT_EQ(built[i], 0.0f) << i;
    }
  }
  q[7] = std::nanf("");
  EXPECT_THROW(core::build_robot_encoder_input(
      contract, q.data(), v.data(), roots.data(), robot, built.data()), std::invalid_argument);
}

// A window as the Motion Mamba generator sends it: frames [first, first + frames) at
// 50 Hz, joints in reverse order after the root; joint j of frame k holds 0.01 * k + j.
trajectory_msgs::msg::JointTrajectory motion_message(
  const std::string & id, size_t first, size_t frames)
{
  trajectory_msgs::msg::JointTrajectory msg;
  msg.header.frame_id = id;
  msg.joint_names = {"root_x", "root_y", "root_z", "root_qw", "root_qx", "root_qy", "root_qz"};
  msg.joint_names.insert(msg.joint_names.end(), kJoints.rbegin(), kJoints.rend());
  for (size_t k = first; k < first + frames; ++k) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(30, 0.0);
    point.positions[3] = 1.0;
    for (size_t j = 0; j < 23; ++j) {
      point.positions[7 + 22 - j] = 0.01 * static_cast<double>(k) + static_cast<double>(j);
    }
    point.time_from_start.sec = static_cast<int32_t>(k / 50);
    point.time_from_start.nanosec = static_cast<uint32_t>(k % 50) * 20000000U;
    msg.points.push_back(point);
  }
  return msg;
}

TEST(MotionReferenceInputHandle, AppendsTheContiguousWindowsOfOneMotion)
{
  using Input = ai_sapiens_sim2real::MotionReferenceInput;
  Input slot;
  auto node = std::make_shared<rclcpp::Node>("motion_reference_handle_test");
  ai_sapiens_sim2real::MotionReferenceInputHandle handle(
    node, &slot, "/test/motion_handle", kJoints);
  EXPECT_EQ(handle.on_trajectory(motion_message("walk#1", 0, 103)), nullptr);
  EXPECT_EQ(handle.on_trajectory(motion_message("walk#1", 103, 104)), nullptr);
  handle.update(rclcpp::Time{});
  EXPECT_EQ(slot.count, 2U);
  EXPECT_EQ(slot.frames, 207U);
  EXPECT_EQ(slot.motion_key, core::checkpoint_key("walk#1"));
  EXPECT_FLOAT_EQ(slot.values[150 * Input::kFrameValues], 1.0f);          // root w
  EXPECT_FLOAT_EQ(slot.values[150 * Input::kFrameValues + 4 + 2], 3.5f);  // joint 2, by name

  const auto good = motion_message("walk#1", 207, 4);
  EXPECT_NE(handle.on_trajectory(motion_message("walk#1", 300, 4)), nullptr);  // a window lost
  EXPECT_NE(handle.on_trajectory(motion_message("turn#2", 3, 4)), nullptr);    // not from 0
  EXPECT_NE(handle.on_trajectory(motion_message("", 207, 4)), nullptr);
  EXPECT_NE(handle.on_trajectory(motion_message("long#3", 0, 3001)), nullptr);
  auto bad = good;
  bad.joint_names[9] = "tail_joint";  // a model joint is missing
  EXPECT_NE(handle.on_trajectory(bad), nullptr);
  bad = good;
  bad.points[2].positions[12] = std::nan("");
  EXPECT_NE(handle.on_trajectory(bad), nullptr);
  bad = good;
  bad.points[1].positions[3] = 0.5;  // root quaternion is not unit
  EXPECT_NE(handle.on_trajectory(bad), nullptr);
  bad = good;
  bad.points[3].positions.pop_back();
  EXPECT_NE(handle.on_trajectory(bad), nullptr);
  bad = good;
  bad.points.clear();
  EXPECT_NE(handle.on_trajectory(bad), nullptr);
  handle.update(rclcpp::Time{});
  EXPECT_EQ(slot.count, 2U);  // nothing of a dropped window is kept
  EXPECT_EQ(slot.frames, 207U);

  EXPECT_EQ(handle.on_trajectory(motion_message("turn#2", 0, 5)), nullptr);  // a new motion
  handle.update(rclcpp::Time{});
  EXPECT_EQ(slot.frames, 5U);
  EXPECT_EQ(slot.motion_key, core::checkpoint_key("turn#2"));
}

TEST(WbcTeleopMotion, ConfigNeedsASonicModelAndNoOperatorDevice)
{
  const auto motion = load_behavior(kMotionState, "teleop_motion");
  EXPECT_EQ(motion.input, "motion");
  EXPECT_TRUE(motion.teleop_source.empty());
  auto path = write_root_config(kMotionState);
  auto doc = YAML::LoadFile(path.string());
  doc["state_behaviors"]["teleop_motion"]["model"] = "morph";
  std::ofstream(path) << doc;
  EXPECT_THROW(ai_sapiens_sim2real::RootConfig{path}, std::exception);
}

TEST(WbcTeleopMotion, ExitAfterMotionRequestsOnLossWhenTheMotionEnds)
{
  RuntimeFixture fixture(
    std::string(kMotionState) + "    exit_after_motion: true\n", "teleop_motion");
  fixture.runtime_->enter();
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);  // IDLE: waits, no exit
  fixture.push_motion("walk#1", 2);
  for (int i = 0; i < 4; ++i) {  // frames 0 and 1, then held for reference_timeout (0.04 s)
    EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady) << i;
  }
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());
  EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(fixture.data_.requests.state_name, "Velocity");
}

TEST(WbcTeleopMotion, PlaysAMotionThatStartsAfterEntryThroughTheRobotEncoder)
{
  RuntimeFixture fixture(kMotionState, "teleop_motion");
  std::vector<ai_sapiens_interfaces::msg::WbcLatent> received;
  auto subscription = fixture.node_->create_subscription<ai_sapiens_interfaces::msg::WbcLatent>(
    "/test/motion_latent", rclcpp::QoS(50),
    [&received](const ai_sapiens_interfaces::msg::WbcLatent & msg) {received.push_back(msg);});
  const auto step = [&fixture]() {
      EXPECT_EQ(fixture.tick(0.02), PolicyUpdateResult::TargetReady);
    };

  fixture.push_motion("before entry", 50);
  fixture.runtime_->enter();
  step();                              // 1: IDLE: a motion from before entry is not played
  step();                              // 2: IDLE
  fixture.push_motion("walk#1", 3);
  step();                              // 3: MOTION, frame 0
  step();                              // 4: frame 1
  step();                              // 5: frame 2, the last received
  step();                              // 6: held
  step();                              // 7: held up to reference_timeout (0.04 s)
  step();                              // 8: over: IDLE
  fixture.push_motion("walk#1", 6);    // more of a motion that already ended
  step();                              // 9: not resumed: IDLE
  fixture.push_motion("turn#2", 2);
  step();                              // 10: MOTION, frame 0 of the new motion
  fixture.push_motion("wave#3", 2);    // replaces the running motion
  step();                              // 11: one stand step (new heading epoch, new blend)
  step();                              // 12: MOTION, frame 1 of wave#3
  fixture.runtime_->flush_diagnostics();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (received.size() < 12U && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(fixture.node_);
  }
  ASSERT_EQ(received.size(), 12U);
  const std::vector<std::string> modes{"IDLE", "IDLE", "MOTION", "MOTION", "MOTION", "MOTION",
    "MOTION", "IDLE", "IDLE", "MOTION", "IDLE", "MOTION"};
  // Stub encoder: the token is the encoder input's first values (selector, one-hot,
  // then the window's first frame of joints): push_motion's 0.1 * (frame + 1).
  const std::vector<float> frames{0.0f, 0.0f, 0.1f, 0.2f, 0.3f, 0.3f, 0.3f, 0.0f, 0.0f, 0.1f,
    0.0f, 0.2f};
  for (size_t i = 0; i < received.size(); ++i) {
    EXPECT_EQ(received[i].mode, modes[i]) << i;
    ASSERT_EQ(received[i].token.size(), 64U);
    EXPECT_FLOAT_EQ(received[i].token[1], 1.0f);  // the robot branch in IDLE and MOTION
    if (modes[i] == "MOTION") {
      EXPECT_FLOAT_EQ(received[i].token[4], frames[i]) << i;
      EXPECT_FLOAT_EQ(received[i].token[26], frames[i]) << i;
    }
  }
  EXPECT_TRUE(fixture.data_.requests.state_name.empty());  // no device: no session loss
}

TEST(WbcTeleopLatent, OperatorStatesPublishTheirEncoderToken)
{
  RuntimeFixture fixture("    latent_topic: /test/operator_latent\n");
  size_t received = 0;
  std::string mode;
  auto subscription = fixture.node_->create_subscription<ai_sapiens_interfaces::msg::WbcLatent>(
    "/test/operator_latent", rclcpp::QoS(50),
    [&](const ai_sapiens_interfaces::msg::WbcLatent & msg) {++received; mode = msg.mode;});
  fixture.runtime_->enter();
  ASSERT_EQ(fixture.tick(), PolicyUpdateResult::TargetReady);
  fixture.runtime_->flush_diagnostics();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (received == 0U && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(fixture.node_);
  }
  EXPECT_EQ(received, 1U);
  EXPECT_EQ(mode, "IDLE");
  // MorphMimic exposes no latent: nothing to publish, no latent input.
  RuntimeFixture morph("", "teleop_morph");
  morph.runtime_->enter();
  EXPECT_EQ(morph.tick(), PolicyUpdateResult::TargetReady);
}

namespace
{
// A policy runtime that returns scripted targets, or throws.
class ScriptedRuntime : public ai_sapiens_sim2real::PolicyRuntimeBase
{
public:
  ScriptedRuntime() {command_.resize(1);}
  void reset() override {}
  void enter() override {}
  ai_sapiens_sim2real::PolicyUpdateResult update(const rclcpp::Duration &) override
  {
    if (throws) {
      throw std::runtime_error("Cyclo WBC human tracking unavailable");
    }
    if (fails) {
      return ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable;
    }
    command_.position[0] = next_target;
    return ai_sapiens_sim2real::PolicyUpdateResult::TargetReady;
  }
  void flush_diagnostics() override {}
  void set_active_behavior(const std::string &, const std::string &) override {}
  const ai_sapiens_sim2real::JointCommand & target_command() const override {return command_;}
  const std::vector<size_t> & controlled_joints() const override {return joints_;}

  bool throws{false};
  bool fails{false};  // a failed or rejected step, as PolicyRuntime reports it
  float next_target{0.5f};

private:
  ai_sapiens_sim2real::JointCommand command_;
  std::vector<size_t> joints_{0};
};

struct SessionFixture
{
  SessionFixture()
  {
    data.resize(1U, 1U);
    data.sensors.joint_pos[0] = 0.9f;  // the measured entry posture
    pico.is_status_fresh = pico.is_tracking = pico.is_calibrated = true;
    pico.mode = ai_sapiens_sim2real::TeleopSourceMode::Idle;
    session = std::make_unique<ai_sapiens_sim2real::OperatorSessionRuntime>(
      std::make_shared<rclcpp::Node>("operator_session_test"), "teleop_cyclo_bfm", "Velocity",
      &pico, &data, &inner, [this]() {return input_available;},
      std::vector<ai_sapiens_sim2real::PositionLimit>{std::pair<float, float>{-1.0f, 1.0f}},
      0.08, 0.04);  // 4 startup steps, 2 transition steps
  }
  ai_sapiens_sim2real::SharedControlData data;
  ai_sapiens_sim2real::TeleopSourceInput pico;
  ScriptedRuntime inner;
  bool input_available{true};
  std::unique_ptr<ai_sapiens_sim2real::OperatorSessionRuntime> session;
};
}  // namespace

TEST(OperatorSessionRuntime, APolicyStepExceptionRequestsOnLossInsteadOfThrowing)
{
  // The live input can expire between the availability check and the policy step
  // (CycloHumanObservation::compute throws): the RT loop must not see the exception.
  SessionFixture f;
  f.session->enter();
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  f.inner.throws = true;
  ai_sapiens_sim2real::PolicyUpdateResult result{};
  EXPECT_NO_THROW(result = f.session->update(rclcpp::Duration::from_seconds(0.02)));
  EXPECT_EQ(result, ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(f.data.requests.state_name, "Velocity");
  // Requested once; the inner runtime is not stepped again.
  f.inner.throws = false;
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable);
}

TEST(OperatorSessionRuntime, AFailedPolicyStepRequestsOnLossAtOnce)
{
  SessionFixture f;
  f.session->enter();
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  f.inner.fails = true;
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(f.data.requests.state_name, "Velocity");
}

TEST(OperatorSessionRuntime, MissingInputRequestsOnLossBeforeThePolicyStep)
{
  SessionFixture f;
  f.session->enter();
  f.input_available = false;
  f.inner.throws = true;  // would throw if it were stepped
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(f.data.requests.state_name, "Velocity");
}

TEST(OperatorSessionRuntime, PoseSwitchEndsTheStateWhenTheOperatorLeavesPose)
{
  SessionFixture f;
  f.pico.pose_switch = true;
  f.pico.mode = ai_sapiens_sim2real::TeleopSourceMode::Pose;
  f.session->enter();
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  f.pico.mode = ai_sapiens_sim2real::TeleopSourceMode::Idle;
  EXPECT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetUnavailable);
  EXPECT_EQ(f.data.requests.state_name, "Velocity");
}

TEST(OperatorSessionRuntime, TheEntryOffsetStaysInsideTheJointLimits)
{
  // Entry posture 0.9, first target 0.5: offset 0.4, decaying over 4 steps. The live
  // target then rises to 0.95: 0.95 + 0.75 * 0.4 = 1.25 without the clamp (limit 1.0).
  SessionFixture f;
  f.session->enter();
  ASSERT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  EXPECT_NEAR(f.session->target_command().position[0], 0.5f + 0.75f * 0.4f, 1e-6f);
  f.inner.next_target = 0.95f;
  for (int step = 0; step < 3; ++step) {
    ASSERT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
      ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
    EXPECT_LE(f.session->target_command().position[0], 1.0f);
  }
  EXPECT_NEAR(f.session->target_command().position[0], 0.95f, 1e-6f);  // offset decayed
}

TEST(OperatorSessionRuntime, ReportsThePolicyInputAgeWhileActive)
{
  SessionFixture f;
  int taken = 0;
  f.session->set_input_age([&taken]() {++taken; return 123.0f;});
  testing::internal::CaptureStderr();
  f.session->flush_diagnostics();  // no policy step yet: nothing to report
  EXPECT_EQ(taken, 0);
  f.session->enter();
  ASSERT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  f.session->flush_diagnostics();
  // Once per five seconds: the next step's flush stays quiet.
  ASSERT_EQ(f.session->update(rclcpp::Duration::from_seconds(0.02)),
    ai_sapiens_sim2real::PolicyUpdateResult::TargetReady);
  f.session->flush_diagnostics();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_EQ(taken, 1);
  EXPECT_NE(log.find("teleop_cyclo_bfm input age max 123 ms"), std::string::npos) << log;
}
