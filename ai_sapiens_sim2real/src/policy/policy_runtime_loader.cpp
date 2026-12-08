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
//
// Author: Kiwoong Park

#include "ai_sapiens_sim2real/policy/policy_runtime_loader.hpp"

#include <filesystem>
#include <map>
#include <utility>

#include "ai_sapiens_sim2real/policy/mimic/mimic_policy_runtime.hpp"
#include "ai_sapiens_sim2real/policy/blinkmimic/blinkmimic_policy_runtime.hpp"
#include "ai_sapiens_sim2real/policy/cyclo_wbc/human_observation.hpp"
#include "ai_sapiens_sim2real/policy/operator_session_runtime.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_runtime.hpp"
#include "ai_sapiens_sim2real/policy/supermimic/supermimic_policy_runtime.hpp"

namespace ai_sapiens_sim2real
{
namespace
{
using PolicyAsset = std::pair<std::filesystem::path, std::filesystem::path>;

PolicyAsset policy_asset(const RootConfig::PolicyBehavior & behavior)
{
  return {std::filesystem::canonical(behavior.policy_path),
    std::filesystem::canonical(behavior.sim2real_config_path)};
}

std::vector<Sim2RealConfig> preflight_policy_configs(
  const std::vector<RootConfig::PolicyBehavior> & behaviors)
{
  // Parse every configuration before opening any ONNX model, so a later YAML
  // error cannot be hidden behind an earlier model load failure.
  std::vector<Sim2RealConfig> configs;
  configs.reserve(behaviors.size());
  for (const auto & behavior : behaviors) {
    configs.emplace_back(behavior.sim2real_config_path);
  }
  return configs;
}

class PolicyRuntimeLoader
{
public:
  PolicyRuntimeLoader(
    rclcpp::Node::SharedPtr node, std::shared_ptr<ActionFaultRecorder> recorder)
  : node_(std::move(node)), fault_recorder_(std::move(recorder)) {}

  LoadedPolicyRuntimes load(SharedControlData * data, const RootConfig & root_config);

private:
  struct RuntimeCache
  {
    std::map<PolicyAsset, BlinkMimicPolicyRuntime *> blinkmimic;
    std::map<PolicyAsset, SuperMimicPolicyRuntime *> supermimic;
  };

  LoadedPolicyRuntimes::Entry load_runtime(
    SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
    const Sim2RealConfig & config, RuntimeCache & cache);
  LoadedPolicyRuntimes::Entry load_blinkmimic(
    SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
    const Sim2RealConfig & config, RuntimeCache & cache);
  LoadedPolicyRuntimes::Entry load_supermimic(
    SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
    const Sim2RealConfig & config, RuntimeCache & cache);
  LoadedPolicyRuntimes::Entry load_wbc_teleop(
    SharedControlData * data, const WbcTeleopBehavior & behavior);
  PolicyRuntime * add_runtime(SharedControlData * data, std::unique_ptr<PolicyRuntime> runtime);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ActionFaultRecorder> fault_recorder_;
  LoadedPolicyRuntimes loaded_;
};

LoadedPolicyRuntimes PolicyRuntimeLoader::load(
  SharedControlData * shared_data, const RootConfig & root_config)
{
  auto behaviors = root_config.policy_behaviors();
  for (auto it = behaviors.begin(); it != behaviors.end(); ) {
    if (it->available) {
      ++it;
      continue;
    }
    RCLCPP_WARN(node_->get_logger(),
      "[PolicyController] %s disabled: model asset not installed (optional)", it->name.c_str());
    it = behaviors.erase(it);
  }
  const auto configs = preflight_policy_configs(behaviors);
  RCLCPP_INFO(node_->get_logger(), "[PolicyController] preflighted %zu policy configuration(s)",
    behaviors.size());

  RuntimeCache cache;
  for (size_t i = 0; i < behaviors.size(); ++i) {
    loaded_.behaviors.emplace(behaviors[i].name,
      load_runtime(shared_data, behaviors[i], configs[i], cache));
  }

  // Teleoperation policies load their models here like any other policy.
  for (const auto & behavior : root_config.wbc_teleop_behaviors()) {
    if (behavior.available) {
      loaded_.behaviors.emplace(behavior.name, load_wbc_teleop(shared_data, behavior));
    }
  }
  return std::move(loaded_);
}

LoadedPolicyRuntimes::Entry PolicyRuntimeLoader::load_runtime(
  SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
  const Sim2RealConfig & config, RuntimeCache & cache)
{
  if (config.observations()["cyclo_wbc_human"]) {
    if (behavior.mimic) {throw std::runtime_error("Cyclo WBC human encoder requires kind: policy");}
    // The observation throws without its live input: only the operator session
    // (input check, exceptions -> on_loss) may drive it in the RT loop.
    if (behavior.teleop_source.empty()) {
      throw std::runtime_error("state_behaviors." + behavior.name +
              ": a cyclo_wbc_human policy needs teleop_source");
    }
    const auto & joints = data->joint_map.controller_joint_names;
    auto observations = std::make_unique<CycloHumanObservation>(node_, config, joints, data);
    auto * human = observations.get();
    auto * policy = add_runtime(data, std::make_unique<PolicyRuntime>(
          node_, behavior.name, behavior.policy_path.string(), config, joints, data,
          nullptr, std::move(observations)));
    auto session = std::make_unique<OperatorSessionRuntime>(
      node_, behavior.name, behavior.on_loss, &data->teleop_sources.at(behavior.teleop_source),
      data, policy, [policy]() {return policy->inputs_available();},
      config.joint_properties().position_limits, behavior.startup_seconds,
      behavior.mode_transition_seconds, config.step_dt());
    session->set_input_age([human]() {return human->take_max_age_ms();});
    // Cyclo-BFM's export split at its latent next to it (human_encoder.onnx,
    // decoder.onnx): the RT step runs the split (as MorphMimic) and the z32
    // goes out on /ai_sapiens/wbc/latent.
    const auto dir = behavior.policy_path.parent_path().parent_path();
    if (std::filesystem::exists(dir / "human_encoder.onnx") &&
      std::filesystem::exists(dir / "decoder.onnx"))
    {
      auto split = std::make_unique<CycloSplitInference>(
        dir / "human_encoder.onnx", dir / "decoder.onnx", behavior.policy_path,
        inference_options(*node_));
      policy->set_inference([raw = split.get()](auto & obs) {return raw->run(obs);});
      session->enable_latent(std::move(split), "/ai_sapiens/wbc/latent");
    }
    auto * raw = session.get();
    loaded_.instances.push_back(std::move(session));
    return {raw, behavior.action_transition, {}};
  }

  if (config.observations()["blinkmimic"]) {
    return load_blinkmimic(data, behavior, config, cache);
  }

  if (config.observations()["supermimic"]) {
    return load_supermimic(data, behavior, config, cache);
  }

  const auto & joints = data->joint_map.controller_joint_names;
  std::unique_ptr<PolicyRuntime> runtime;
  if (behavior.mimic) {
    runtime = MimicPolicyRuntime::create(node_, behavior.name, behavior.policy_path.string(),
      config, *behavior.mimic, joints, data);
  } else {
    runtime = std::make_unique<PolicyRuntime>(node_, behavior.name, behavior.policy_path.string(),
      config, joints, data);
  }

  return {add_runtime(data, std::move(runtime)), behavior.action_transition, {}};
}

LoadedPolicyRuntimes::Entry PolicyRuntimeLoader::load_blinkmimic(
  SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
  const Sim2RealConfig & config, RuntimeCache & cache)
{
  if (!behavior.mimic) {
    throw std::runtime_error("BlinkMimic requires a kind: mimic behavior and a motion CSV");
  }

  const auto asset = policy_asset(behavior);
  auto & runtime = cache.blinkmimic[asset];
  std::string reference_name = behavior.name;
  if (!runtime) {
    reference_name = asset.first.string();
    auto created = BlinkMimicPolicyRuntime::create(node_, reference_name, asset.first.string(),
      config, *behavior.mimic, data->joint_map.controller_joint_names, data);
    runtime = created.get();
    add_runtime(data, std::move(created));
  } else {
    runtime->add_motion(reference_name, *behavior.mimic);
  }

  return {runtime, behavior.action_transition,
    [runtime, reference_name]() {runtime->select_motion(reference_name);}, true};
}

LoadedPolicyRuntimes::Entry PolicyRuntimeLoader::load_supermimic(
  SharedControlData * data, const RootConfig::PolicyBehavior & behavior,
  const Sim2RealConfig & config, RuntimeCache & cache)
{
  const bool is_motion =
    config.observations()["supermimic"]["encoder"].as<std::string>() == "motion";
  if (is_motion != behavior.mimic.has_value()) {
    throw std::runtime_error(
      "SuperMimic motion encoder requires kind: mimic; velocity encoder requires kind: policy");
  }

  const auto asset = policy_asset(behavior);
  auto & runtime = cache.supermimic[asset];
  std::string reference_name = behavior.name;
  if (!runtime) {
    reference_name = asset.first.string();
    auto created = SuperMimicPolicyRuntime::create(node_, reference_name, asset.first.string(),
      config, behavior.mimic, data->joint_map.controller_joint_names, data);
    runtime = created.get();
    add_runtime(data, std::move(created));
  } else if (behavior.mimic) {
    runtime->add_motion(reference_name, *behavior.mimic);
  }

  std::function<void()> select_reference;
  if (behavior.mimic) {
    select_reference = [runtime, reference_name]() {runtime->select_motion(reference_name);};
  }

  return {runtime, behavior.action_transition, std::move(select_reference),
    behavior.mimic.has_value()};
}

LoadedPolicyRuntimes::Entry PolicyRuntimeLoader::load_wbc_teleop(
  SharedControlData * data, const WbcTeleopBehavior & behavior)
{
  auto runtime = std::make_unique<WbcTeleopRuntime>(node_, behavior, data);
  auto * raw = runtime.get();
  loaded_.instances.push_back(std::move(runtime));
  return {raw, behavior.action_transition, {}};
}

PolicyRuntime * PolicyRuntimeLoader::add_runtime(
  SharedControlData * shared_data, std::unique_ptr<PolicyRuntime> runtime)
{
  if (shared_data->policy.input.size() < runtime->observation_size()) {
    shared_data->resize_observation(runtime->observation_size());
  }

  runtime->set_fault_recorder(fault_recorder_);
  auto * raw = runtime.get();
  loaded_.instances.push_back(std::move(runtime));
  return raw;
}

}  // namespace

LoadedPolicyRuntimes load_policy_runtimes(
  rclcpp::Node::SharedPtr node, SharedControlData * data, const RootConfig & root_config,
  std::shared_ptr<ActionFaultRecorder> fault_recorder)
{
  return PolicyRuntimeLoader(std::move(node), std::move(fault_recorder)).load(data, root_config);
}

}  // namespace ai_sapiens_sim2real
