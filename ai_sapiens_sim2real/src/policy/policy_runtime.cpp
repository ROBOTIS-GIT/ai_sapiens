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

#include "ai_sapiens_sim2real/policy/policy_runtime.hpp"

#include <cmath>

#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "ai_sapiens_sim2real/policy/diagnostics/policy_diagnostics.hpp"

namespace ai_sapiens_sim2real
{
namespace
{

bool contains_joint_name(
  const std::vector<std::string> & joint_names,
  const std::string & joint_name)
{
  return std::find(joint_names.begin(), joint_names.end(), joint_name) != joint_names.end();
}

std::string action_size_mismatch_message(
  const std::string & label,
  size_t actual_size,
  size_t expected_size)
{
  return label + " action size " + std::to_string(actual_size) +
         " does not match policy_joints size " + std::to_string(expected_size);
}

}  // namespace

PolicyRuntime::PolicyRuntime(
  rclcpp::Node::SharedPtr node,
  std::string state_name,
  std::string model_path,
  const Sim2RealConfig & sim2real_config,
  const std::vector<std::string> & controller_joint_names,
  SharedControlData * shared_data,
  const MotionReference * reference_motion,
  std::unique_ptr<PolicyObservation> observations)
: sensors_(&shared_data->sensors)
  , policy_(&shared_data->policy)
  , requests_(&shared_data->requests)
  , shared_data_(shared_data)
  , node_(std::move(node))
  , output_(&shared_data->output)
  , active_velocity_command_ranges_(&shared_data->active_velocity_command_ranges)
  , mode_(&shared_data->mode)
  , state_name_(std::move(state_name))
  , model_path_(std::move(model_path))
  , sim2real_config_path_(sim2real_config.path())
{
  obs_manager_ = std::move(observations);
  is_reference_mimic_ = reference_motion != nullptr;
  load_sim2real_config(sim2real_config, controller_joint_names);
  log_joint_coverage(controller_joint_names);
  log_loading();
  load_onnx_model();
  const size_t observation_size = initialize_observations(sim2real_config, reference_motion);
  initialize_target_command();
  initialize_diagnostics(controller_joint_names);
  set_active_behavior(state_name_, state_name_);

  log_ready(observation_size);
}

PolicyRuntime::~PolicyRuntime() = default;

void PolicyRuntime::set_active_behavior(const std::string & state, const std::string & behavior)
{
  diagnostic_context_.state = state;
  diagnostic_context_.behavior = behavior;
}

void PolicyRuntime::set_diagnostic_motion(const std::string & motion_file, size_t frame)
{
  diagnostic_context_.motion_file = motion_file;
  diagnostic_context_.motion_frame = frame;
}

size_t PolicyRuntime::initialize_observations(
  const Sim2RealConfig & config, const MotionReference * reference_motion)
{
  const size_t observation_size =
    create_observation_manager(config, shared_data_, reference_motion);
  gait_clock_ = make_gait_clock(config.observations(), step_dt_);
  validate_observation_size(observation_size);
  obs_buffer_[onnx_input_name_].resize(observation_size);
  return observation_size;
}

void PolicyRuntime::initialize_target_command()
{
  target_command_.resize(joint_context_.policy_joint_names.size());
  target_command_.stiffness = joint_properties_.stiffness;
  target_command_.damping = joint_properties_.damping;
}

void PolicyRuntime::initialize_diagnostics(const std::vector<std::string> & controller_joints)
{
  FaultPolicyMetadata metadata;
  metadata.state = state_name_;
  metadata.model = model_path_;
  metadata.config_path = sim2real_config_path_.string();

  metadata.policy_joints = joint_context_.policy_joint_names;
  metadata.controller_joints = controller_joints;
  metadata.input_names = inference_->get_input_names();
  metadata.input_shapes = inference_->get_input_shapes();

  metadata.step_dt = step_dt_;
  metadata.action_limit = action_safety_limits_.absolute_position_rad;
  metadata.action_change_limit = action_safety_limits_.delta_rad;
  metadata.raw_action_boundary = action_safety_limits_.raw_action_boundary;

  metadata.layouts[onnx_input_name_] = obs_manager_->layout();

  diagnostics_ = std::make_unique<PolicyDiagnostics>(
    std::move(metadata), node_->get_logger());
}

void PolicyRuntime::set_fault_recorder(std::shared_ptr<ActionFaultRecorder> recorder)
{
  diagnostics_->set_recorder(std::move(recorder));
}

void PolicyRuntime::flush_diagnostics()
{
  diagnostics_->flush_diagnostics();
}

void PolicyRuntime::reset()
{
  diagnostics_->reset();
  accumulated_period_ = step_dt_;
  if (obs_manager_) {
    obs_manager_->reset();
  }
}

void PolicyRuntime::enter()
{
  diagnostics_->reset();
  install_joint_properties();
  install_velocity_command_ranges();
  reset_episode_state();
  seed_action_reference();
  on_enter();
  obs_manager_->reset();  // after on_enter(): seeds history from the state it sets
}

void PolicyRuntime::install_joint_properties() const
{
  const size_t policy_joint_count = joint_context_.policy_joint_names.size();
  if (joint_properties_.default_position.size() != policy_joint_count ||
    joint_properties_.stiffness.size() != policy_joint_count ||
    joint_properties_.damping.size() != policy_joint_count ||
    joint_properties_.position_limits.size() != policy_joint_count)
  {
    throw std::runtime_error("Policy state '" + state_name_ + "' joint property size mismatch");
  }

  // Scatter each policy joint's properties into its robot-joint slot. Slots for
  // joints this policy does not control are never touched, so they keep the
  // previous behavior's gains and defaults (see BehaviorOutput).
  const auto & action_properties = action_pipeline_.properties();
  for (size_t policy_index = 0; policy_index < policy_joint_count; ++policy_index) {
    const size_t controller_index = joint_context_.policy_to_controller[policy_index];
    output_->default_joint_pos[static_cast<Eigen::Index>(controller_index)] =
      joint_properties_.default_position[policy_index];
    output_->feedforward[controller_index] = 0.0f;
    output_->action_scale[controller_index] = action_properties.scale[policy_index];
    output_->action_offset[controller_index] = action_properties.offset[policy_index];
    output_->position_limits[controller_index] =
      joint_properties_.position_limits[policy_index];
  }
}

void PolicyRuntime::install_velocity_command_ranges() const
{
  *active_velocity_command_ranges_ = velocity_command_ranges_;
}

void PolicyRuntime::reset_episode_state()
{
  policy_->episode_time = 0.0f;
  if (policy_->last_action.size() < joint_context_.policy_joint_names.size()) {
    throw std::runtime_error("Policy state '" + state_name_ + "' last_action buffer too small");
  }

  std::fill(policy_->last_action.begin(), policy_->last_action.end(), 0.0f);
  accumulated_period_ = step_dt_;
  consecutive_action_failures_ = 0;
}

void PolicyRuntime::seed_action_reference()
{
  const auto & source = output_->has_published_command ? output_->last_published : output_->command;
  action_reference_.resize(joint_context_.policy_to_controller.size());

  for (size_t j = 0; j < action_reference_.size(); ++j) {
    action_reference_[j] = source.position.at(joint_context_.policy_to_controller[j]);
  }
}

void PolicyRuntime::on_enter()
{
  if (gait_clock_) {
    gait_clock_->reset(policy_->phase_state);

    // Seed adaptive entry history with the current command, preserving legacy ordering.
    if (gait_clock_->resolve_command_before_update()) {
      resolve_active_velocity_command();
    }
  }
}

bool PolicyRuntime::update_reference_state()
{
  if (gait_clock_) {
    gait_clock_->advance(policy_->phase_state, *shared_data_);
  }

  return true;
}

void PolicyRuntime::advance_clocks()
{
  policy_->episode_time += static_cast<float>(step_dt_);
}

PolicyUpdateResult PolicyRuntime::update(const rclcpp::Duration & period)
{
  diagnostics_->accumulate_sensor_interval(period.seconds());

  if (!advance_policy_tick(period)) {
    return PolicyUpdateResult::Skipped;
  }

  if (!update_observation_sources()) {
    return PolicyUpdateResult::TargetUnavailable;
  }

  diagnostics_->begin_capture(policy_->episode_time, shared_data_->sensors, diagnostic_context_);
  const auto action = evaluate_policy_action();
  const auto decision = apply_action(action);
  diagnostics_->finish_capture(action, shared_data_->sensors, decision);
  advance_clocks();

  return action.is_accepted() ? PolicyUpdateResult::TargetReady :
         PolicyUpdateResult::TargetUnavailable;
}

bool PolicyRuntime::update_observation_sources()
{
  // Preserve legacy phase timing: command-reset clocks use the previous resolved command.
  const bool requires_current_command =
    gait_clock_ && gait_clock_->resolve_command_before_update();

  if (requires_current_command) {
    resolve_active_velocity_command();
  }

  if (!update_reference_state()) {
    return false;
  }

  if (!requires_current_command) {
    resolve_active_velocity_command();
  }

  return true;
}

bool PolicyRuntime::advance_policy_tick(const rclcpp::Duration & period)
{
  // Accumulate measured control periods and run the policy at configured step_dt.
  accumulated_period_ += period.seconds();
  if (accumulated_period_ < step_dt_) {
    // Let the GPU backend wake the device one control period before the next policy step.
    if (accumulated_period_ + period.seconds() >= step_dt_) {
      inference_->prepare();
    }
    return false;
  }

  // Drop whole elapsed steps without looping on large time jumps.
  accumulated_period_ = std::fmod(accumulated_period_, step_dt_);
  return true;
}

void PolicyRuntime::resolve_active_velocity_command()
{
  const auto & active = *active_velocity_command_ranges_;
  switch (shared_data_->mode.velocity_source) {
    case VelocitySource::Zero:
      mode_->velocity_commands.setZero();
      break;
    case VelocitySource::Api: {
        const auto & raw = shared_data_->api.velocity_command_raw;
        mode_->velocity_commands.x() = clamp_to_axis(raw.x(), active.linear_x);
        mode_->velocity_commands.y() = clamp_to_axis(raw.y(), active.linear_y);
        mode_->velocity_commands.z() = clamp_to_axis(raw.z(), active.angular_z);
        break;
      }
    case VelocitySource::Teleop: {
        const auto & normalized = shared_data_->teleop.velocity_command_normalized;
        mode_->velocity_commands.x() = scale_unit_to_axis(normalized.x(), active.linear_x);
        mode_->velocity_commands.y() = scale_unit_to_axis(normalized.y(), active.linear_y);
        mode_->velocity_commands.z() = scale_unit_to_axis(normalized.z(), active.angular_z);
        break;
      }
  }
}

void PolicyRuntime::compute_observation()
{
  // ObservationManager returns the full scaled/clipped/history observation.
  obs_buffer_[onnx_input_name_] = obs_manager_->compute();
  policy_->input = obs_buffer_[onnx_input_name_];
}

std::vector<float> PolicyRuntime::run_policy_inference()
{
  diagnostics_->capture_input(obs_buffer_);
  auto output = inference_run_ ? inference_run_(obs_buffer_) : inference_->run(obs_buffer_);
  diagnostics_->capture_output(output);
  return output;
}

PolicyActionResult PolicyRuntime::evaluate_policy_action()
{
  PolicyActionResult result;

  try {
    compute_observation();
    result.raw = run_policy_inference();
    result.processed = action_pipeline_.process(result.raw);
    validate_action_dimensions(result);
    result.validation = validate_action(result.raw, result.processed,
      is_reference_mimic_ ? &action_reference_ : nullptr, action_safety_limits_);

    result.status = result.validation.is_valid() ?
      PolicyActionStatus::Accepted : PolicyActionStatus::ActionRejected;
  } catch (const std::exception & e) {
    result.error = e.what();
    result.status = PolicyActionStatus::InferenceFailed;
  }

  return result;
}

PolicyActionDecision PolicyRuntime::apply_action(const PolicyActionResult & action)
{
  PolicyActionDecision decision;
  decision.previous_failures = consecutive_action_failures_;
  decision.max_failures = kMaxConsecutiveActionFailures;

  if (action.is_accepted()) {
    commit_action(action);
    decision.outcome = PolicyActionOutcome::Accepted;
  } else {
    decision.outcome = reject_action(action.status);
  }

  decision.failures = consecutive_action_failures_;
  return decision;
}

void PolicyRuntime::validate_action_dimensions(const PolicyActionResult & action) const
{
  const size_t count = joint_context_.policy_joint_names.size();

  if (action.raw.size() != count) {
    throw std::runtime_error(action_size_mismatch_message("Raw", action.raw.size(), count));
  }

  if (action.processed.size() != count) {
    throw std::runtime_error(action_size_mismatch_message("Processed", action.processed.size(),
        count));
  }
}

void PolicyRuntime::commit_action(const PolicyActionResult & action)
{
  // Only validated actions may update the target and feedback for the next tick.
  std::copy(action.processed.begin(), action.processed.end(), target_command_.position.begin());
  std::copy(action.raw.begin(), action.raw.end(), policy_->last_action.begin());
  action_reference_ = action.processed;
  consecutive_action_failures_ = 0;
}

PolicyActionOutcome PolicyRuntime::reject_action(PolicyActionStatus status)
{
  // Preserve the elapsed time slot without feeding the rejected sample back.
  obs_manager_->reject_latest();

  // Exceptions and invalid targets share one budget, reset only by acceptance.
  ++consecutive_action_failures_;

  if (consecutive_action_failures_ < kMaxConsecutiveActionFailures) {
    return PolicyActionOutcome::Retry;
  }

  if (status == PolicyActionStatus::ActionRejected) {
    requests_->action_limit_exceeded = true;
  } else {
    requests_->damping = true;
  }

  return PolicyActionOutcome::Damping;
}

const std::string & PolicyRuntime::state_name() const
{
  return state_name_;
}

void PolicyRuntime::load_sim2real_config(
  const Sim2RealConfig & sim2real_config,
  const std::vector<std::string> & controller_joint_names)
{
  joint_context_.policy_joint_names = sim2real_config.policy_joints();
  // Policy joints may be a subset of the robot joints; every policy joint
  // must exist on the robot, but not the other way around.
  joint_context_.policy_to_controller = make_source_indices_for_target(
    controller_joint_names, joint_context_.policy_joint_names, "robot_joint_order",
    "policy_joints");

  step_dt_ = sim2real_config.step_dt();
  accumulated_period_ = step_dt_;

  joint_properties_ = sim2real_config.joint_properties();
  action_pipeline_ = ActionPipeline(sim2real_config.action_properties());

  if (action_pipeline_.size() != joint_context_.policy_joint_names.size()) {
    throw std::runtime_error("Policy state '" + state_name_ +
      "' action size does not match policy_joints");
  }

  if (const auto & ranges = sim2real_config.velocity_command_ranges()) {
    velocity_command_ranges_ = *ranges;
  }
}

void PolicyRuntime::log_joint_coverage(
  const std::vector<std::string> & controller_joint_names) const
{
  const bool covers_all_controller_joints =
    joint_context_.policy_joint_names.size() == controller_joint_names.size();
  if (covers_all_controller_joints) {
    return;
  }

  std::string uncontrolled;
  for (const auto & name : controller_joint_names) {
    if (contains_joint_name(joint_context_.policy_joint_names, name)) {
      continue;
    }

    if (!uncontrolled.empty()) {
      uncontrolled += ", ";
    }

    uncontrolled += name;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "[PolicyRuntime] '%s' controls %zu/%zu joints; uncontrolled joints keep their previous "
    "commands and gains (uncontrolled: %s)",
    state_name_.c_str(),
    joint_context_.policy_joint_names.size(),
    controller_joint_names.size(),
    uncontrolled.c_str());
}

void PolicyRuntime::log_loading() const
{
  std::cout << "\n"
            << "[PolicyRuntime] ==================================================\n"
            << "[PolicyRuntime] Loading behavior: " << state_name_ << "\n"
            << "[PolicyRuntime] Model: " << model_path_ << "\n"
            << "[PolicyRuntime] sim2real.yaml: " << sim2real_config_path_.string() << "\n"
            << "[PolicyRuntime] --------------------------------------------------"
            << std::endl;
  RCLCPP_INFO(
    node_->get_logger(),
    "[PolicyRuntime] loading %s from %s",
    state_name_.c_str(),
    model_path_.c_str());
}

// Sim2RealNode declares these parameters. Nodes without them (tests) run the control
// thread without realtime priority, so the workers keep normal scheduling too.
InferenceOptions inference_options(const rclcpp::Node & node)
{
  InferenceOptions options;
  node.get_parameter_or("device", options.device, options.device);
  node.get_parameter_or("gpu_wakeup", options.gpu_wakeup, options.gpu_wakeup);
  int control_priority = 0;
  node.get_parameter_or("thread_priority", control_priority, 0);
  // Helper threads serve the control thread, so they run just below it.
  options.worker_priority = std::max(control_priority - 1, 0);
  return options;
}

void PolicyRuntime::load_onnx_model()
{
  inference_ = std::make_unique<OnnxInference>(model_path_, inference_options(*node_));
  const auto & input_names = inference_->get_input_names();
  if (input_names.size() != 1) {
    throw std::runtime_error(
      "Policy state '" + state_name_ + "' must have exactly one ONNX input");
  }

  onnx_input_name_ = input_names[0];

  // Validate ONNX output size before RT updates.
  const auto output_size = static_cast<size_t>(inference_->get_output_size());
  const auto action_size = action_pipeline_.size();
  if (output_size != action_size) {
    throw std::runtime_error("Policy state '" + state_name_ + "' ONNX output size " +
      std::to_string(output_size) + " does not match action size " +
      std::to_string(action_size));
  }
}

size_t PolicyRuntime::create_observation_manager(
  const Sim2RealConfig & sim2real_config,
  const SharedControlData * shared_data,
  const MotionReference * reference_motion)
{
  if (!obs_manager_) {
    obs_manager_ = std::make_unique<ObservationManager>(
      sim2real_config.observations(), shared_data, joint_context_, reference_motion);
  }

  const auto expected_name = obs_manager_->input_name();
  if (!expected_name.empty() && expected_name != onnx_input_name_) {
    throw std::runtime_error("Policy observation input name does not match ONNX: " + expected_name);
  }
  return obs_manager_->get_observation_size();
}

void PolicyRuntime::validate_observation_size(size_t observation_size) const
{
  const auto & input_sizes = inference_->get_input_sizes();
  const int64_t expected_size = input_sizes.empty() ? 0 : input_sizes[0];
  const int64_t actual_size = static_cast<int64_t>(observation_size);

  if (expected_size != actual_size) {
    throw std::runtime_error(
      "Policy state '" + state_name_ + "' ONNX input expects " +
      std::to_string(expected_size) +
      " values, but sim2real observations produce " + std::to_string(observation_size));
  }
}

void PolicyRuntime::log_ready(size_t observation_size) const
{
  std::cout << "[PolicyRuntime] Ready: " << state_name_
            << " (obs=" << observation_size
            << ", action=" << inference_->get_output_size() << ")\n"
            << "[PolicyRuntime] ==================================================\n"
            << std::endl;
}

}  // namespace ai_sapiens_sim2real
