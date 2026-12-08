// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>
#include "ai_sapiens_sim2real/policy/cyclo_wbc/human_observation.hpp"

#include "ai_sapiens_sim2real/controllers/policy_controller.hpp"
#include "ai_sapiens_sim2real/policy/blinkmimic/blinkmimic_observation.hpp"
#include "ai_sapiens_sim2real/policy/mimic/motion_source.hpp"
#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"

using namespace ai_sapiens_sim2real;
using HumanCommand = ai_sapiens_interfaces::msg::CycloWbcHumanCommand;

template<class Command>
void verify_human_stream(bool full_body)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  auto pattern = (std::filesystem::temp_directory_path() / "cyclo-wbc-test-XXXXXX").string();
  ASSERT_NE(::mkdtemp(pattern.data()), nullptr);
  const auto path = std::filesystem::path(pattern) / "human.yaml";
  auto yaml =
    YAML::Load(
    R"(
step_dt: 0.02
actions: {joint_pos: {offset: default_position, clip: null}}
observations: {cyclo_wbc_human: {schema: cyclo.wbc.human.v1, topic: test_human}}
)");
  for (int i = 0; i < 23; ++i) {
    const auto joint = "joint_" + std::to_string(i);
    yaml["policy_joints"].push_back(joint);
    yaml["actions"]["joint_pos"]["scale"].push_back(0.5);
    yaml["joint_properties"][joint] = YAML::Load(
      "{default_position: 0.1, stiffness: 10, damping: 1, position_limit: null}");
  }
  const size_t width = full_body ? 83u : 17u;
  if (full_body) {
    yaml["observations"]["cyclo_wbc_human"]["schema"] = "cyclo.wbc.human.fullbody.v2";
  }
  std::ofstream(path) << yaml;
  const Sim2RealConfig config(path);
  std::filesystem::remove(path);
  std::filesystem::remove(pattern);
  auto joints = config.policy_joints();
  std::reverse(joints.begin(), joints.end());
  SharedControlData data;
  data.resize(23, 23);
  for (int j = 0; j < 23; ++j) {
    data.sensors.joint_pos[j] = j;
    data.sensors.joint_vel[j] = -j;
  }
  data.sensors.orientation = Eigen::Quaternionf::Identity();
  data.sensors.is_imu_usable = true;
  auto node = std::make_shared<rclcpp::Node>("cyclo_wbc_human_test");
  CycloHumanObservation obs(node, config, joints, &data);
  EXPECT_FALSE(obs.available());
  auto pub = node->create_publisher<Command>("test_human",
    rclcpp::SensorDataQoS().keep_last(1));
  for (int i = 0; i < 200 && !pub->get_subscription_count(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(pub->get_subscription_count(), 1u);
  Command msg;
  msg.header.frame_id = full_body ? "cyclo_wbc_fullbody_soma" : "cyclo_wbc_heading";
  msg.valid = true;
  for (size_t i = 0; i < msg.command.size(); ++i) {
    msg.command[i] = static_cast<float>(i);
  }
  const auto deliver = [&](double age, bool expected) {
      msg.header.stamp = node->now() - rclcpp::Duration::from_seconds(age);
      pub->publish(msg);
      for (int i = 0; i < 40; ++i) {
        rclcpp::spin_some(node);
        if (obs.available() == expected) {return;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      FAIL() << "Unexpected tracker availability";
    };
  deliver(0, true);
  auto values = obs.compute();
  ASSERT_EQ(values.size(), 750 + 5 * width);
  // The capture age compute() used is kept for diagnostics and cleared when read.
  const float fresh_age_ms = obs.take_max_age_ms();
  EXPECT_GT(fresh_age_ms, 0.0f);
  EXPECT_LT(fresh_age_ms, 100.0f);
  EXPECT_FLOAT_EQ(obs.take_max_age_ms(), 0.0f);
  for (size_t t = 0; t < 10; ++t) {
    EXPECT_FLOAT_EQ(values[t * 75], 21.9f);
    EXPECT_FLOAT_EQ(values[t * 75 + 23], -22.f);
    EXPECT_FLOAT_EQ(values[t * 75 + 51], -1.f);
    EXPECT_FLOAT_EQ(values[t * 75 + 52], 0.f);
  }
  EXPECT_TRUE(std::equal(msg.command.begin(), msg.command.end(), values.begin() + 750));
  obs.reject_latest();
  data.sensors.joint_pos[22] = 0;
  values = obs.compute();
  EXPECT_FLOAT_EQ(values[0], -.1f);
  EXPECT_TRUE(std::equal(msg.command.begin() + width, msg.command.end(), values.begin() + 750));
  EXPECT_FLOAT_EQ(values.back(), full_body ? msg.command.back() : 0.f);
  // Repeated loss notifications do not expire or extend the last good packet.
  const auto lost = std::chrono::steady_clock::now();
  msg.valid = false;
  while (std::chrono::steady_clock::now() - lost < std::chrono::milliseconds(160)) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(obs.available());
  values = obs.compute();
  EXPECT_GE(obs.take_max_age_ms(), 150.0f);  // the pose held across the dropout
  for (size_t t = 0; t < 5; ++t) {
    for (size_t j = 0; j < width; ++j) {
      EXPECT_FLOAT_EQ(values[750 + t * width + j],
        (j < 13 || j >= 17) ? msg.command[4 * width + j] : 0.f);
    }
  }
  data.sensors.is_imu_usable = false;
  EXPECT_FALSE(obs.available());
  data.sensors.is_imu_usable = true;
  while (std::chrono::steady_clock::now() - lost < std::chrono::milliseconds(3050)) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FALSE(obs.available());
  EXPECT_THROW(obs.compute(), std::runtime_error);
  msg.valid = true;
  deliver(0, true);
  deliver(-1, false);
  deliver(0, true);
  msg.command[7] = std::numeric_limits<float>::quiet_NaN();
  deliver(0, false);
  msg.command[7] = 0;
  deliver(0, true);
  EXPECT_TRUE(obs.available());
}

TEST(CycloWbc, HumanStreamHoldsPoseAcrossTrackingDropoutAndExpires)
{
  verify_human_stream<HumanCommand>(false);
}

TEST(CycloWbc, FullBodyStreamHoldsRotationsAndZerosOnlyRates)
{
  verify_human_stream<ai_sapiens_interfaces::msg::CycloWbcFullBodyCommand>(true);
}


TEST(CycloWbc, PreviewInputsAndActionsMatchTrainer)
{
  const char * root = std::getenv("CYCLO_PREVIEW_PARITY_DIR");
  if (!root) {GTEST_SKIP() << "Requires a local export and recorded preview parity fixture";}
  const std::filesystem::path base(root);
  const Sim2RealConfig mc(base / "bundle/motion.yaml"), hc(base / "bundle/human.yaml");
  const auto rows = YAML::LoadFile((base / "fixture/expected.json").string());
  ASSERT_GT(rows.size(), 1U);
  SharedControlData data;
  data.resize(23, 23);
  data.sensors.is_imu_usable = true;
  MimicBehavior mimic;
  mimic.motion_file = base / "fixture/motion.csv";
  mimic.source = std::make_shared<MotionSource>(mimic.motion_file.string(), 50.0f,
    mc.policy_joints());
  BlinkMimicObservation mo(mc, mimic, mc.policy_joints(), &data);
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  auto node = std::make_shared<rclcpp::Node>("cyclo_preview_test");
  CycloHumanObservation ho(node, hc, hc.policy_joints(), &data);
  EXPECT_EQ(ho.get_observation_size(), 2434U);
  EXPECT_EQ(mo.get_observation_size(), 1420U);
  EXPECT_FALSE(ho.available());
  using Preview = ai_sapiens_interfaces::msg::CycloWbcPreviewCommand;
  auto pub = node->create_publisher<Preview>("cyclo_wbc/preview_command",
    rclcpp::SensorDataQoS().keep_last(1));
  for (int i = 0; !pub->get_subscription_count() && i < 200; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(pub->get_subscription_count(), 1U);
  OnnxInference motion((base / "bundle/motion.onnx").string());
  OnnxInference human((base / "bundle/human.onnx").string());
  float motion_error = 0, human_error = 0, goal_error = 0;
  Preview msg;
  msg.header.frame_id = "cyclo_wbc_smpl24_zup";
  msg.valid = true;
  for (const auto & row : rows) {
    const auto index = row["frame"].as<size_t>();
    while (mo.frame_index() < index && mo.has_frame()) {mo.advance();}
    ASSERT_TRUE(mo.has_frame());
    const auto q = row["q"].as<std::vector<float>>();
    const auto qd = row["qd"].as<std::vector<float>>();
    const auto prev = row["prev"].as<std::vector<float>>();
    for (size_t j = 0; j < 23; ++j) {
      data.sensors.joint_pos[j] = q.at(j);
      data.sensors.joint_vel[j] = qd.at(j);
      data.policy.last_action[j] = prev.at(j);
    }
    const auto quat = row["imu"].as<std::vector<float>>();
    data.sensors.orientation = Eigen::Quaternionf(quat[0], quat[1], quat[2], quat[3]);
    for (int j = 0; j < 3; ++j) {
      data.sensors.angular_velocity[j] = row["gyro"][j].as<float>();
    }
    const auto command = row["sample"].as<std::vector<float>>();
    const auto ref = row["motion_goal"].as<std::vector<float>>();
    const auto motion_input = mo.compute();
    ASSERT_EQ(ref.size(), 670U);
    for (size_t k = 0; k < ref.size(); ++k) {
      goal_error = std::max(goal_error, std::abs(motion_input.at(750 + k) - ref[k]));
    }
    ASSERT_EQ(command.size(), msg.command.size());
    std::copy(command.begin(), command.end(), msg.command.begin());
    msg.header.stamp = node->now();
    pub->publish(msg);
    rclcpp::spin_some(node);
    ASSERT_TRUE(ho.available());
    const auto human_input = ho.compute();
    ASSERT_EQ(human_input.size(), 2434U);
    ASSERT_TRUE(std::equal(command.begin(), command.end(), human_input.begin() + 750)) << index;
    std::unordered_map<std::string, std::vector<float>> mi{{"observations", motion_input}};
    std::unordered_map<std::string, std::vector<float>> hi{{"observations", human_input}};
    const auto ma = motion.run(mi);
    const auto ha = human.run(hi);
    for (size_t j = 0; j < 23; ++j) {
      ASSERT_TRUE(std::isfinite(ma.at(j)) && std::isfinite(ha.at(j)));
      motion_error = std::max(motion_error, std::abs(ma[j] - row["motion_action"][j].as<float>()));
      human_error = std::max(human_error, std::abs(ha[j] - row["human_action"][j].as<float>()));
    }
  }
  EXPECT_LT(goal_error, .0001f);
  EXPECT_LT(motion_error, .0001f);
  EXPECT_LT(human_error, .0001f);
  RecordProperty("motion_goal_max_abs", std::to_string(goal_error));
  RecordProperty("motion_action_max_abs", std::to_string(motion_error));
  RecordProperty("human_action_max_abs", std::to_string(human_error));
  const auto original_stamp = msg.header.stamp;
  // Re-publishing a captured window cannot renew its deadline.
  std::this_thread::sleep_for(std::chrono::milliseconds(205));
  pub->publish(msg);
  rclcpp::spin_some(node);
  ASSERT_TRUE(ho.available());
  auto values = ho.compute();
  for (size_t t = 0; t < 10; ++t) {
    ASSERT_TRUE(std::equal(msg.command.end() - 168, msg.command.end(),
      values.begin() + 750 + t * 168));
  }
  std::this_thread::sleep_for(std::chrono::seconds(3));
  msg.header.stamp = original_stamp;
  pub->publish(msg);
  rclcpp::spin_some(node);
  EXPECT_FALSE(ho.available());
  msg.header.stamp = node->now();
  msg.command[3] = 5.0f;
  pub->publish(msg);
  rclcpp::spin_some(node);
  EXPECT_FALSE(ho.available());
}

TEST(CycloWbc, PreviewRuntimeLoaderRequestsVelocityWithoutTracking)
{
  const char * config = std::getenv("CYCLO_PREVIEW_FSM_CONFIG");
  if (!config) {GTEST_SKIP() << "Requires a local root YAML and its assets";}
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  auto node = std::make_shared<rclcpp::Node>("cyclo_preview_fallback_test");
  const RootConfig root(config);
  SharedControlData data;
  data.resize(23, 23);
  data.joint_map.controller_joint_names = root.controller_joints();
  data.sensors.is_imu_usable = true;
  data.teleop.unavailable = false;
  PolicyController controller(node, root, &data);
  ModeDecision decision;
  decision.active_behavior_kind = BehaviorKind::Policy;
  decision.active_state_name = "CycloPreviewHuman";
  decision.active_policy_name = "cyclo_preview_human";
  decision.transition_count = 1;
  controller.update(decision, node->now(), rclcpp::Duration::from_seconds(.02));
  EXPECT_EQ(data.requests.state_name, "Velocity");
}
