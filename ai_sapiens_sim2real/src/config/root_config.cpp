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

#include "ai_sapiens_sim2real/config/root_config.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ai_sapiens_sim2real/config/config_utils.hpp"
#include "ai_sapiens_sim2real/config/root_config_validator.hpp"
#include "ai_sapiens_sim2real/policy/mimic/motion_source.hpp"

namespace ai_sapiens_sim2real
{

namespace
{

std::filesystem::path asset_relative_path(const std::string & path)
{
  auto normalized = path;
  while (!normalized.empty() && normalized.front() == '/') {
    normalized.erase(normalized.begin());
  }
  while (!normalized.empty() && normalized.back() == '/') {
    normalized.pop_back();
  }

  return std::filesystem::path(normalized);
}

std::string missing_asset_message(
  const YAML::Node & asset_node,
  const std::string & field_path,
  const std::vector<std::filesystem::path> & roots)
{
  const auto asset = asset_relative_path(asset_node.as<std::string>());
  const auto mark = asset_node.Mark();
  std::string message = "Field: " + field_path;

  if (!mark.is_null()) {
    message += " (line " + std::to_string(mark.line + 1) + ")";
  }
  message += "\n  Asset directory not found: " + asset.generic_string();
  message += "\n  Searched:";

  for (const auto & root : roots) {
    message += "\n    - " + (root / asset).lexically_normal().string();
  }

  message += "\n  Check the asset spelling, policy_asset_roots, and installed asset directories.";
  return message;
}

void require_root_sections(const YAML::Node & document)
{
  require_yaml_map(document["authority"], "authority");
  require_yaml_map(document["state_behaviors"], "state_behaviors");
  require_yaml_map(document["state_machine"], "state_machine");
  require_yaml_map(document["teleop_input"], "teleop_input");
  require_yaml_map(document["teleop_conditions"], "teleop_conditions");
}

std::vector<std::string> read_controller_joint_names(const YAML::Node & document)
{
  auto joint_names = read_string_sequence(document, "robot_joint_order");
  validate_unique_names(joint_names, "robot_joint_order");

  return joint_names;
}

ActionTransitionConfig resolve_action_transition_config(
  const YAML::Node & transition,
  ActionTransitionConfig config = {},
  const std::string & field = "policy_action_transition")
{
  if (!transition.IsDefined()) {
    return config;
  }

  require_yaml_map(transition, field);
  try {
    if (transition["enabled"].IsDefined()) {
      config.enabled = transition["enabled"].as<bool>();
    }
    if (transition["duration"].IsDefined()) {
      config.duration = transition["duration"].as<double>();
    }
  } catch (const YAML::Exception &) {
    throw std::runtime_error(
      field + " requires boolean enabled and numeric duration");
  }
  if (!std::isfinite(config.duration) || config.duration < 0.0) {
    throw std::runtime_error(
      field + ".duration must be finite and non-negative");
  }

  return config;
}

AuthorityConfig read_authority_config(const YAML::Node & document)
{
  const auto authority = document["authority"];
  const auto api_entry = authority["api_entry"];
  require_yaml_map(api_entry, "authority.api_entry");

  AuthorityConfig config;
  if (authority["teleop_overrides_cmd_vel"]) {
    config.teleop_overrides_cmd_vel = authority["teleop_overrides_cmd_vel"].as<bool>();
  }
  if (api_entry["warmup_duration"]) {
    config.api_entry_warmup_duration = api_entry["warmup_duration"].as<double>();
  }
  if (api_entry["require_neutral_cmd_vel"]) {
    config.api_entry_require_neutral_cmd_vel = api_entry["require_neutral_cmd_vel"].as<bool>();
  }
  if (api_entry["velocity_neutral_threshold"]) {
    config.api_entry_velocity_neutral_threshold =
      api_entry["velocity_neutral_threshold"].as<float>();
  }

  config.api_entry_allowed_from_states = read_required_yaml_string_sequence(
    api_entry["allowed_from_states"],
    "authority.api_entry.allowed_from_states");
  config.default_velocity_state = read_required_yaml_string(
    authority["default_velocity_state"],
    "authority.default_velocity_state");

  return config;
}

bool is_policy_behavior_kind(const std::string & kind)
{
  return kind == "policy" || kind == "mimic";
}

bool is_mimic_behavior(const YAML::Node & behavior_node)
{
  return behavior_node["kind"].as<std::string>() == "mimic";
}

bool is_wbc_teleop_behavior(const YAML::Node & behavior_node)
{
  const auto kind = behavior_node["kind"];
  return kind && kind.as<std::string>() == "wbc_teleop";
}

// Per-joint target slew limits of the GR00T WBC K1 deployment (rad/s, K1 order;
// K1_WBC_ACTIVE_TARGET_SLEW_RATES_RAD_S).
const std::vector<double> kWbcTeleopSlewRates{
  4.0, 3.0, 1.5, 3.0, 3.0, 2.5, 4.0, 3.5, 1.5, 3.0, 2.5, 2.0,
  1.5, 8.0, 4.0, 5.5, 7.0, 5.5, 8.0, 4.0, 5.0, 7.0, 4.5};

void require_positive_finite_timeout(double timeout, const std::string & path)
{
  if (!std::isfinite(timeout) || timeout <= 0.0) {
    throw std::runtime_error(path + " must be finite and positive");
  }
}

void validate_teleop_timeouts(const OperatorCommandInputOptions & options)
{
  require_positive_finite_timeout(options.teleop_input_timeout, "teleop_input.timeout");
  require_positive_finite_timeout(
    options.teleop_vel_command_timeout, "teleop_input.vel_command_timeout");
  if (options.teleop_vel_command_timeout > options.teleop_input_timeout) {
    throw std::runtime_error(
            "teleop_input.vel_command_timeout must not exceed teleop_input.timeout");
  }
}

double read_optional_positive(
  const YAML::Node & node, const std::string & key, double fallback, const std::string & path)
{
  const double value = node[key] ? node[key].as<double>() : fallback;
  require_positive_finite_timeout(value, path + "." + key);
  return value;
}

}  // namespace

RootConfig::RootConfig(const std::filesystem::path & path)
: path_(std::filesystem::absolute(path))
  , config_dir_(path_.parent_path())
  , document_(load_yaml_file(path_, "root config"))
{
  with_yaml_file_context(
    path_, "root config",
    [&] {
      require_root_sections(document_);
      policy_action_transition_ =
      resolve_action_transition_config(document_["policy_action_transition"]);

      controller_joints_ = read_controller_joint_names(document_);

      SharedControlData shared_data;
      shared_data.joint_map.controller_joint_names = controller_joints_;

      state_behaviors_config_ = StateBehaviorsConfig::from_yaml(document_, shared_data);
      teleop_conditions_config_ = TeleopConditionsConfig::from_yaml(document_);
      selectors_config_ = SelectorsConfig::from_yaml(document_);
      state_machine_config_ = StateMachineConfig::from_yaml(document_, state_behaviors_config_);
      authority_config_ = read_authority_config(document_);

      RootConfigValidator(
        state_machine_config_,
        state_behaviors_config_,
        teleop_conditions_config_,
        selectors_config_,
        authority_config_).validate();
    });

  // Fail at load time, like the rest of the schema, not at controller startup.
  static_cast<void>(teleop_sources());
  static_cast<void>(wbc_teleop_behaviors());
}

std::vector<std::string> RootConfig::controller_joints() const
{
  return controller_joints_;
}

OperatorCommandInputOptions RootConfig::operator_command_input_options() const
{
  OperatorCommandInputOptions options;
  with_yaml_file_context(
    path_, "root config",
    [&] {
      const auto teleop_input = document_["teleop_input"];
      const auto plugin_node = teleop_input["plugin"];
      const auto config_node = teleop_input["config"];

      const auto config_file = read_required_yaml_string(config_node, "teleop_input.config");
      const auto config_path = resolve_config_path(config_dir_, config_file);

      options.teleop_input_plugin = read_required_yaml_string(plugin_node, "teleop_input.plugin");
      options.teleop_input_config_path = config_path.string();
      if (teleop_input["timeout"]) {
        options.teleop_input_timeout = teleop_input["timeout"].as<double>();
      }
      options.teleop_vel_command_timeout = options.teleop_input_timeout;
      if (teleop_input["vel_command_timeout"]) {
        options.teleop_vel_command_timeout = teleop_input["vel_command_timeout"].as<double>();
      }
      validate_teleop_timeouts(options);
    });

  (void)load_yaml_file(options.teleop_input_config_path, "teleop input plugin config");
  return options;
}

const AuthorityConfig & RootConfig::authority_config() const
{
  return authority_config_;
}

const StateMachineConfig & RootConfig::state_machine_config() const
{
  return state_machine_config_;
}

const StateBehaviorsConfig & RootConfig::state_behaviors_config() const
{
  return state_behaviors_config_;
}

const TeleopConditionsConfig & RootConfig::teleop_conditions_config() const
{
  return teleop_conditions_config_;
}

const SelectorsConfig & RootConfig::selectors_config() const
{
  return selectors_config_;
}

std::vector<RootConfig::PolicyBehavior> RootConfig::policy_behaviors() const
{
  return with_yaml_file_context(
    path_, "root config",
    [&] {
      std::vector<PolicyBehavior> behaviors;
      for (const auto & item : document_["state_behaviors"]) {
        const std::string name = item.first.as<std::string>();
        const auto behavior_node = item.second;
        const auto kind_node = behavior_node["kind"];
        const std::string kind = kind_node ? kind_node.as<std::string>() : "";
        if (!is_policy_behavior_kind(kind)) {
          continue;
        }

        behaviors.push_back(read_policy_behavior(name, behavior_node));
      }

      return behaviors;
    });
}

std::vector<TeleopSourceConfig> RootConfig::teleop_sources() const
{
  return with_yaml_file_context(
    path_, "root config",
    [&] {
      std::vector<TeleopSourceConfig> sources;
      const auto node = document_["teleop_sources"];
      if (yaml_node_is_missing(node)) {
        return sources;
      }

      require_yaml_map(node, "teleop_sources");
      for (const auto & item : node) {
        TeleopSourceConfig source;
        source.name = item.first.as<std::string>();
        const std::string path = "teleop_sources." + source.name;
        require_yaml_map(item.second, path);
        source.status_topic =
        read_required_yaml_string(item.second["status_topic"], path + ".status_topic");
        source.status_timeout =
        read_optional_positive(item.second, "status_timeout", source.status_timeout, path);
        source.pose_switch = item.second["pose_switch"] && item.second["pose_switch"].as<bool>();
        sources.push_back(std::move(source));
      }

      return sources;
    });
}

std::string RootConfig::read_on_loss_state(
  const YAML::Node & behavior_node, const std::string & path) const
{
  // Stream loss hands control back to the velocity policy unless configured.
  const auto state = behavior_node["on_loss"] ?
    behavior_node["on_loss"].as<std::string>() : authority_config_.default_velocity_state;
  const auto states = document_["state_machine"]["states"];
  if (!states || !states[state]) {
    throw std::runtime_error(path + ".on_loss references unknown state '" + state + "'");
  }
  return state;
}

std::string RootConfig::read_teleop_source_name(
  const YAML::Node & behavior_node, const std::string & path, bool required) const
{
  if (!behavior_node["teleop_source"]) {
    if (required) {
      throw std::runtime_error(path + ".teleop_source is required");
    }
    return {};
  }
  const auto name =
    read_required_yaml_string(behavior_node["teleop_source"], path + ".teleop_source");
  const auto sources = document_["teleop_sources"];
  if (yaml_node_is_missing(sources) || !sources[name]) {
    throw std::runtime_error(
      path + ".teleop_source references unknown teleop_sources entry '" + name + "'");
  }
  return name;
}

std::vector<WbcTeleopBehavior> RootConfig::wbc_teleop_behaviors() const
{
  return with_yaml_file_context(
    path_, "root config",
    [&] {
      std::vector<WbcTeleopBehavior> behaviors;
      std::unordered_map<std::string, const WbcTeleopBehavior *> topic_owner;
      for (const auto & item : document_["state_behaviors"]) {
        if (is_wbc_teleop_behavior(item.second)) {
          behaviors.push_back(
            read_wbc_teleop_behavior(item.first.as<std::string>(), item.second));
        }
      }
      // One reference handle per topic: every state on it reads the same window
      // (latent states sharing a topic each take only their checkpoint's tokens).
      for (const auto & behavior : behaviors) {
        const auto [it, inserted] = topic_owner.emplace(behavior.reference_topic, &behavior);
        if (!inserted &&
        (it->second->model != behavior.model || it->second->input != behavior.input))
        {
          throw std::runtime_error(
            "state_behaviors." + behavior.name + ".reference_topic " + behavior.reference_topic +
            " is used by " + it->second->name + " with another model or input");
        }
      }
      return behaviors;
    });
}

WbcTeleopBehavior RootConfig::read_wbc_teleop_behavior(
  const std::string & name, const YAML::Node & behavior_node) const
{
  const std::string path = "state_behaviors." + name;
  WbcTeleopBehavior behavior;
  behavior.name = name;
  if (behavior_node["model"]) {
    behavior.model = behavior_node["model"].as<std::string>();
  }
  if (behavior.model != "sonic" && behavior.model != "morph") {
    throw std::runtime_error(
      path +
        ".model must be sonic (GR00T SONIC encoder/decoder), or morph (MorphMimic)");
  }
  // Same asset roots as the ONNX policies; the folder is the model as its WBC
  // deploys it: a SONIC export (training_contract.json +
  // model_step_<N>_{encoder,decoder}.onnx) or a MorphMimic native release
  // (manifest.json, k1.json, model_constants.h, human_packed.onnx).
  behavior.optional = behavior_node["optional"] && behavior_node["optional"].as<bool>();
  try {
    behavior.model_dir = behavior_asset_path(behavior_node, name);
  } catch (const std::runtime_error &) {
    if (!behavior.optional) {
      throw;
    }
    behavior.available = false;  // models are installed per robot, outside the repository
  }
  if (behavior_node["input"]) {
    behavior.input = behavior_node["input"].as<std::string>();
  }
  if (behavior.input != "operator" && behavior.input != "latent" && behavior.input != "motion") {
    throw std::runtime_error(path + ".input must be operator, latent or motion");
  }
  if (behavior.input != "operator" && behavior.model != "sonic") {
    throw std::runtime_error(
            path + ": input " + behavior.input +
            " needs a SONIC model (an exposed token, a robot encoder)");
  }
  behavior.reference_topic =
    read_required_yaml_string(behavior_node["reference_topic"], path + ".reference_topic");
  // A latent state is driven by a program, not an operator device; it may still
  // name one to end with its session.
  behavior.teleop_source =
    read_teleop_source_name(behavior_node, path, behavior.input == "operator");
  if (behavior_node["latent_topic"]) {
    behavior.latent_topic = behavior_node["latent_topic"].as<std::string>();
  }
  behavior.on_loss = read_on_loss_state(behavior_node, path);
  if (behavior_node["ramp_seconds"]) {  // 0 disables the ramp (MorphMimic deployment)
    behavior.ramp_seconds = behavior_node["ramp_seconds"].as<double>();
    if (!std::isfinite(behavior.ramp_seconds) || behavior.ramp_seconds < 0.0) {
      throw std::runtime_error(path + ".ramp_seconds must be finite and non-negative");
    }
  }
  behavior.mode_transition_seconds = read_optional_positive(
    behavior_node, "mode_transition_seconds", behavior.mode_transition_seconds, path);
  behavior.reference_timeout =
    read_optional_positive(behavior_node, "reference_timeout", behavior.reference_timeout, path);
  behavior.exit_after_motion =
    behavior_node["exit_after_motion"] && behavior_node["exit_after_motion"].as<bool>();
  if (behavior.exit_after_motion && behavior.input != "motion") {
    throw std::runtime_error(path + ".exit_after_motion needs input: motion");
  }
  behavior.slew_rates = behavior_node["slew_rates"] ?
    behavior_node["slew_rates"].as<std::vector<double>>() : kWbcTeleopSlewRates;
  if (behavior.slew_rates.size() != kWbcTeleopSlewRates.size() ||
    !std::all_of(behavior.slew_rates.begin(), behavior.slew_rates.end(),
    [](double r) {return std::isfinite(r) && r > 0.0;}))
  {
    throw std::runtime_error(path + ".slew_rates must list 23 positive values (rad/s)");
  }
  if (behavior_node["enforce_slew_limits"]) {
    behavior.enforce_slew_limits = behavior_node["enforce_slew_limits"].as<bool>();
  }
  if (behavior_node["enforce_effort_limit"]) {
    behavior.enforce_effort_limit = behavior_node["enforce_effort_limit"].as<bool>();
  }
  if (behavior_node["startup"]) {
    behavior.startup = behavior_node["startup"].as<std::string>();
  }
  if (behavior.startup != "transition" && behavior.startup != "initial_offset") {
    throw std::runtime_error(path + ".startup must be transition or initial_offset");
  }
  behavior.startup_seconds =
    read_optional_positive(behavior_node, "startup_seconds", behavior.startup_seconds, path);
  // The entry blends from the previous command to the policy target, like the
  // WBC's 3 s transition from the measured posture.
  behavior.action_transition = resolve_action_transition_config(
    behavior_node["policy_action_transition"], policy_action_transition_,
    path + ".policy_action_transition");
  if (!behavior.action_transition.enabled || behavior.action_transition.duration <= 0.0) {
    throw std::runtime_error(
      path + " requires an enabled policy_action_transition with a positive duration");
  }
  if (behavior_node["mode_transition"]) {
    behavior.mode_transition = behavior_node["mode_transition"].as<std::string>();
    if (behavior.mode_transition != "crossfade" && behavior.mode_transition != "initial_offset") {
      throw std::runtime_error(path + ".mode_transition must be crossfade or initial_offset");
    }
  }
  for (auto [key, value] : {
      std::pair<const char *, double *>{"entry_max_joint_speed", &behavior.entry_max_joint_speed},
      {"entry_max_angular_speed", &behavior.entry_max_angular_speed},
      {"entry_max_command", &behavior.entry_max_command},
      {"reference_hold_seconds", &behavior.reference_hold_seconds}})
  {
    *value = read_optional_positive(behavior_node, key, *value, path);
  }
  if (behavior_node["pose_entry_hold_seconds"]) {
    behavior.pose_entry_hold_seconds = behavior_node["pose_entry_hold_seconds"].as<double>();
    if (!std::isfinite(behavior.pose_entry_hold_seconds) ||
      behavior.pose_entry_hold_seconds < 0.0)
    {
      throw std::runtime_error(path + ".pose_entry_hold_seconds must be finite and >= 0");
    }
  } else {
    behavior.pose_entry_hold_seconds = behavior.startup == "initial_offset" ?
      behavior.startup_seconds : behavior.action_transition.duration;
  }
  return behavior;
}

RootConfig::PolicyBehavior RootConfig::read_policy_behavior(
  const std::string & name,
  const YAML::Node & behavior_node) const
{
  PolicyBehavior behavior;
  behavior.name = name;
  behavior.action_transition = resolve_action_transition_config(
    behavior_node["policy_action_transition"], policy_action_transition_,
    "state_behaviors." + name + ".policy_action_transition");
  const std::string path = "state_behaviors." + name;
  behavior.teleop_source = read_teleop_source_name(behavior_node, path, false);
  if (!behavior.teleop_source.empty()) {
    behavior.on_loss = read_on_loss_state(behavior_node, path);
    for (auto [key, value] : {
        std::pair<const char *, double *>{"entry_max_joint_speed", &behavior.entry_max_joint_speed},
        {"entry_max_angular_speed", &behavior.entry_max_angular_speed},
        {"entry_max_command", &behavior.entry_max_command},
        {"startup_seconds", &behavior.startup_seconds},
        {"mode_transition_seconds", &behavior.mode_transition_seconds}})
    {
      *value = read_optional_positive(behavior_node, key, *value, path);
    }
  }
  behavior.optional = behavior_node["optional"] && behavior_node["optional"].as<bool>();
  try {
    behavior.policy_path = behavior_policy_path(behavior_node, name);
    behavior.sim2real_config_path = behavior_sim2real_config_path(behavior_node, name);
  } catch (const std::runtime_error &) {
    if (!behavior.optional) {
      throw;
    }
    behavior.available = false;  // installed per robot, outside the repository
    return behavior;
  }

  if (is_mimic_behavior(behavior_node)) {
    behavior.mimic = build_mimic_behavior(name, behavior_node);
  }

  return behavior;
}

MimicBehavior RootConfig::build_mimic_behavior(
  const std::string & name, const YAML::Node & behavior_node) const
{
  const auto node = behavior_node_with_mimic_defaults(behavior_node);
  auto mimic = read_mimic_behavior(name, node);
  validate_mimic_behavior(name, mimic);
  mimic.source = get_or_create_motion_source(mimic.motion_file, mimic.fps);
  return mimic;
}

MimicBehavior RootConfig::read_mimic_behavior(
  const std::string & name, const YAML::Node & node) const
{
  const auto motion_path = behavior_motion_file_path(node, name);
  if (!motion_path) {
    throw std::runtime_error("state_behaviors." + name + " requires motion or motion_file");
  }

  MimicBehavior mimic;
  mimic.motion_file = *motion_path;
  mimic.fps = node["fps"] ? node["fps"].as<float>() : 50.0f;
  mimic.time_start = node["time_start"] ? node["time_start"].as<float>() : 0.0f;
  mimic.time_end = read_mimic_time_end(node);
  mimic.on_complete = read_mimic_on_complete(node);
  return mimic;
}

void RootConfig::validate_mimic_behavior(
  const std::string & name, const MimicBehavior & mimic) const
{
  if (!std::isfinite(mimic.fps) || mimic.fps <= 0) {
    throw std::runtime_error("state_behaviors." + name + ".fps must be finite and positive");
  }
  if (!mimic.on_complete.empty() && mimic.on_complete != "stay") {
    require_known_mimic_completion_state(mimic.on_complete, name);
  }
}

std::shared_ptr<MotionSource> RootConfig::get_or_create_motion_source(
  const std::filesystem::path & motion_file, float fps) const
{
  std::lock_guard<std::mutex> lock(motion_sources_mutex_);
  const auto key = std::make_pair(motion_file.string(), fps);
  const auto found = motion_sources_.find(key);
  if (found != motion_sources_.end()) {
    return found->second;
  }

  auto source = std::make_shared<MotionSource>(motion_file.string(), fps, controller_joints_);
  motion_sources_.emplace(key, source);
  return source;
}

std::optional<float> RootConfig::read_mimic_time_end(const YAML::Node & node) const
{
  // A numeric time_end caps the window; absent or "auto" plays to the end.
  const auto time_end = node["time_end"];
  if (!time_end ||
    (time_end.IsScalar() && time_end.as<std::string>() == "auto"))
  {
    return std::nullopt;
  }

  return time_end.as<float>();
}

std::string RootConfig::read_mimic_on_complete(const YAML::Node & node) const
{
  return node["on_complete"] ? node["on_complete"].as<std::string>() : std::string{};
}

void RootConfig::require_known_mimic_completion_state(
  const std::string & state_name,
  const std::string & behavior_name) const
{
  const auto states = document_["state_machine"]["states"];
  if (!states || !states[state_name]) {
    throw std::runtime_error(
      "state_behaviors." + behavior_name +
      ".on_complete references unknown state '" + state_name + "'");
  }
}

YAML::Node RootConfig::behavior_node_with_mimic_defaults(
  const YAML::Node & behavior_node) const
{
  YAML::Node node = YAML::Clone(behavior_node);
  const auto defaults = document_["mimic_defaults"];
  if (yaml_node_is_missing(defaults)) {
    return node;
  }
  require_yaml_map(defaults, "mimic_defaults");

  if (!node["fps"] && defaults["fps"]) {
    node["fps"] = defaults["fps"].as<float>();
  }
  if (!node["time_start"] && defaults["time_start"]) {
    node["time_start"] = defaults["time_start"].as<float>();
  }
  if (!node["time_end"] && defaults["time_end"]) {
    const auto value = defaults["time_end"];
    if (!value.IsScalar() || value.as<std::string>() != "auto") {
      node["time_end"] = value.as<float>();
    }
  }
  if (!node["on_complete"] && defaults["on_complete"]) {
    node["on_complete"] = defaults["on_complete"].as<std::string>();
  }

  return node;
}

std::vector<std::filesystem::path> RootConfig::policy_asset_roots() const
{
  const auto roots = document_["policy_asset_roots"];
  require_yaml_node(roots, "policy_asset_roots");

  std::vector<std::filesystem::path> resolved_roots;
  if (roots.IsScalar()) {
    resolved_roots.push_back(resolve_config_path(config_dir_, roots.as<std::string>()));
  } else if (roots.IsSequence()) {
    for (const auto & root : roots) {
      resolved_roots.push_back(resolve_config_path(config_dir_, root.as<std::string>()));
    }
  } else {
    throw std::runtime_error("policy_asset_roots must be a path or sequence of paths");
  }

  if (resolved_roots.empty()) {
    throw std::runtime_error("policy_asset_roots must not be empty");
  }

  return resolved_roots;
}

std::filesystem::path RootConfig::behavior_asset_path(
  const YAML::Node & behavior_node, const std::string & name) const
{
  if (!behavior_node["asset"]) {
    throw std::runtime_error("state_behaviors." + name + " requires asset");
  }

  const auto asset = asset_relative_path(behavior_node["asset"].as<std::string>());
  const auto roots = policy_asset_roots();
  for (const auto & root : roots) {
    const auto candidate = root / asset;
    if (std::filesystem::is_directory(candidate)) {
      return candidate;
    }
  }

  throw std::runtime_error(
    missing_asset_message(behavior_node["asset"], "state_behaviors." + name + ".asset", roots));
}

std::filesystem::path RootConfig::behavior_policy_path(
  const YAML::Node & behavior_node, const std::string & name) const
{
  std::filesystem::path path;
  if (behavior_node["policy_path"]) {
    path = resolve_config_path(config_dir_, behavior_node["policy_path"].as<std::string>());
  } else {
    path = behavior_asset_path(behavior_node, name) / "exported" / "policy.onnx";
  }

  require_existing_file(path, "state_behaviors." + name + " policy");
  return path;
}

std::filesystem::path RootConfig::behavior_sim2real_config_path(
  const YAML::Node & behavior_node, const std::string & name) const
{
  std::filesystem::path path;
  if (behavior_node["sim2real_yaml_path"]) {
    const auto sim2real_config_file = behavior_node["sim2real_yaml_path"].as<std::string>();
    path = resolve_config_path(config_dir_, sim2real_config_file);
  } else {
    path = behavior_asset_path(behavior_node, name) / "params" / "sim2real.yaml";
  }

  require_existing_file(path, "state_behaviors." + name + " sim2real_yaml");
  return path;
}

std::optional<std::filesystem::path> RootConfig::behavior_motion_file_path(
  const YAML::Node & behavior_node, const std::string & name) const
{
  std::filesystem::path path;
  if (behavior_node["motion_file"]) {
    path = resolve_config_path(config_dir_, behavior_node["motion_file"].as<std::string>());
  } else if (behavior_node["motion"]) {
    const auto motion_file = behavior_node["motion"].as<std::string>();
    if (std::filesystem::path(motion_file).extension() != ".csv") {
      throw std::runtime_error(
        "state_behaviors." + name + ".motion must include the .csv extension");
    }

    path = behavior_asset_path(behavior_node, name) / "params" / asset_relative_path(motion_file);
  } else {
    return std::nullopt;
  }

  require_existing_file(path, "state_behaviors." + name + " motion");
  return path;
}

}  // namespace ai_sapiens_sim2real
