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

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{

const char * wbc_teleop_loss_name(WbcTeleopLoss loss)
{
  switch (loss) {
    case WbcTeleopLoss::None: return "none";
    case WbcTeleopLoss::TeleopSourceStale: return "teleop_source_stale";
    case WbcTeleopLoss::TeleopSourceStopped: return "teleop_source_stopped";
    case WbcTeleopLoss::TeleopSourceRecalibrated: return "teleop_source_recalibrated";
    case WbcTeleopLoss::OperatorIdle: return "operator_idle";
    case WbcTeleopLoss::PolicyFault: return "policy_fault";
  }
  return "unknown";
}

WbcTeleopRuntime::WbcTeleopRuntime(
  rclcpp::Node::SharedPtr node, WbcTeleopBehavior behavior, SharedControlData * shared_data)
: node_(std::move(node)),
  behavior_(std::move(behavior)),
  model_(wbc_teleop::make_wbc_teleop_model(behavior_)),
  sensors_(&shared_data->sensors),
  teleop_(behavior_.teleop_source.empty() ?
    nullptr : &shared_data->teleop_sources.at(behavior_.teleop_source)),
  reference_(behavior_.input == "latent" ?
    nullptr : &shared_data->teleop_references[behavior_.reference_topic]),
  requests_(&shared_data->requests),
  output_(&shared_data->output)
{
  // The model's joints, by name, in the robot's controller order.
  const auto & robot = shared_data->joint_map.controller_joint_names;
  const auto & joints = model_->joints();
  for (const auto & name : joints.joint_names) {
    const auto it = std::find(robot.begin(), robot.end(), name);
    if (it == robot.end()) {
      throw std::runtime_error(behavior_.model_dir.string() + ": joint " + name +
              " is not in robot_joint_order");
    }
    controlled_joints_.push_back(static_cast<size_t>(it - robot.begin()));
  }
  if (behavior_.slew_rates.size() != wbc_teleop::kTeleopJoints) {
    throw std::runtime_error("state_behaviors." + behavior_.name + ".slew_rates needs 23 values");
  }
  checkpoint_ = model_->checkpoint();
  if (behavior_.input == "latent") {
    if (model_->latent() == nullptr || checkpoint_.empty()) {
      throw std::runtime_error("state_behaviors." + behavior_.name +
              ": input latent needs a model with an exposed latent (SONIC)");
    }
    latent_ = &shared_data->latent_commands[behavior_.reference_topic];
    checkpoint_key_ = wbc_teleop::checkpoint_key(checkpoint_);
  }
  if (!behavior_.latent_topic.empty() && model_->latent() != nullptr) {
    latent_publisher_ = node_->create_publisher<ai_sapiens_interfaces::msg::WbcLatent>(
      behavior_.latent_topic, rclcpp::QoS(50));
    latent_msg_.state = behavior_.name;
    latent_msg_.checkpoint = checkpoint_;
    latent_msg_.token.resize(model_->latent_size());
  }

  if (const char * trace = std::getenv("WBC_TELEOP_TRACE")) {
    trace_path_ = std::string(trace) + "." + behavior_.name + ".bin";
    trace_.resize(6000);  // 2 min at 50 Hz, allocated here (not on the RT thread)
    RCLCPP_WARN(node_->get_logger(), "[WbcTeleopRuntime] %s: debug trace to %s (%zu bytes/row)",
      behavior_.name.c_str(), trace_path_.c_str(), sizeof(TraceRow));
  }
  target_command_.resize(wbc_teleop::kTeleopJoints);
  for (size_t i = 0; i < wbc_teleop::kTeleopJoints; ++i) {
    target_command_.stiffness[i] = joints.kp[i];
    target_command_.damping[i] = joints.kd[i];
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "[WbcTeleopRuntime] '%s' %s input(%s) reference(%s) teleop_source(%s) on_loss(%s) "
    "latent(%s -> %s)",
    behavior_.name.c_str(), model_->description().c_str(), behavior_.input.c_str(),
    behavior_.reference_topic.c_str(),
    behavior_.teleop_source.empty() ? "none" : behavior_.teleop_source.c_str(),
    behavior_.on_loss.c_str(), checkpoint_.empty() ? "none" : checkpoint_.c_str(),
    latent_publisher_ ? behavior_.latent_topic.c_str() : "not published");
}

namespace
{
// rad/s: standing still in Velocity stays well below; a walking gait exceeds it.
constexpr float kMovingEntryJointSpeed = 1.0f;
}  // namespace

void WbcTeleopRuntime::reset()
{
  model_->reset();
  active_steps_ = 0;
  crossfade_steps_ = crossfade_total_ = 0;
  last_mode_ = ReferenceMode::None;
  in_gap_ = false;
  has_requested_loss_state_ = false;
  consecutive_rejections_ = 0;
}

void WbcTeleopRuntime::enter()
{
  reset();
  accumulated_ = behavior_.policy_dt;  // first policy step on the entry tick
  entry_calibration_id_ = teleop_ != nullptr ? teleop_->calibration_id : 0U;
  teleop_was_pose_ = teleop_ != nullptr && teleop_->mode == TeleopSourceMode::Pose;
  // POSE: the first reference after entry. Entered in POSE (back from Velocity with
  // the operator still driving), the model's stand runs first so the robot settles
  // on the new policy before it follows the operator (a direct POSE entry fell).
  pose_request_count_ = reference_ != nullptr ? reference_->count : 0U;
  pose_hold_steps_ = 0;
  // pose_switch enters on the operator's POSE and follows it at once: the startup
  // offset alone carries the robot from the measured posture.
  if (teleop_was_pose_ && reference_ != nullptr && !teleop_->pose_switch) {
    pose_hold_steps_ = static_cast<size_t>(
      std::round(behavior_.pose_entry_hold_seconds / behavior_.policy_dt));
    pending_pose_entry_log_.store(true, std::memory_order_release);
  }
  if (latent_ != nullptr && select_latent_mode() == ReferenceMode::Latent) {
    pending_latent_entry_log_.store(true, std::memory_order_release);
  }
  read_robot_state();
  // A robot still walking (Velocity) enters mid-step: allowed, but logged.
  float fastest = 0.0f;
  for (const float v : robot_.v) {
    fastest = std::max(fastest, std::abs(v));
  }
  pending_moving_entry_log_.store(
    fastest > kMovingEntryJointSpeed ? fastest : 0.0f, std::memory_order_release);
  last_target_ = robot_.q;  // slew limiting starts from the measured posture
  entry_posture_ = robot_.q;
  startup_steps_ = 0;
  startup_total_ = behavior_.startup == "initial_offset" ?
    static_cast<size_t>(std::round(behavior_.startup_seconds / behavior_.policy_dt)) : 0U;
  std::fill(output_->feedforward.begin(), output_->feedforward.end(), 0.0f);
}

PolicyUpdateResult WbcTeleopRuntime::update(const rclcpp::Duration & period)
{
  if (has_requested_loss_state_) {
    return PolicyUpdateResult::TargetUnavailable;
  }
  if (const auto loss = check_teleop_source(); loss != WbcTeleopLoss::None) {
    return request_loss_state(loss);
  }
  accumulated_ += period.seconds();
  if (accumulated_ < behavior_.policy_dt) {
    return PolicyUpdateResult::Skipped;  // the last target stays in effect
  }
  accumulated_ = std::fmod(accumulated_, behavior_.policy_dt);

  const auto mode = select_mode();
  try {
    read_robot_state();
    run_policy(mode);
  } catch (const std::exception &) {
    return reject("policy_fault", 0, 0.0f);
  }
  if (!shape_target(mode)) {
    return PolicyUpdateResult::TargetUnavailable;
  }
  consecutive_rejections_ = 0;
  return PolicyUpdateResult::TargetReady;
}

WbcTeleopLoss WbcTeleopRuntime::check_teleop_source() const
{
  if (teleop_ == nullptr) {
    return WbcTeleopLoss::None;  // a latent state without an operator device
  }
  if (!teleop_->is_status_fresh) {
    return WbcTeleopLoss::TeleopSourceStale;
  }
  if (teleop_->mode == TeleopSourceMode::Off || !teleop_->is_calibrated) {
    return WbcTeleopLoss::TeleopSourceStopped;
  }
  if (teleop_->calibration_id != entry_calibration_id_) {
    return WbcTeleopLoss::TeleopSourceRecalibrated;
  }
  if (teleop_->pose_switch && teleop_->mode == TeleopSourceMode::Idle) {
    return WbcTeleopLoss::OperatorIdle;
  }
  return WbcTeleopLoss::None;
}

WbcTeleopRuntime::ReferenceMode WbcTeleopRuntime::select_latent_mode()
{
  // The chunk's token for now: tokens[k] belongs to k * dt after receipt; the
  // last one holds for reference_timeout, then the model's stand (IDLE).
  latent_token_ = nullptr;
  if (latent_->count == 0U) {
    return ReferenceMode::Idle;
  }
  if (latent_->checkpoint_key != checkpoint_key_) {
    if (latent_->count != mismatch_count_) {
      mismatch_count_ = latent_->count;
      pending_checkpoint_mismatch_.store(true, std::memory_order_release);
    }
    return ReferenceMode::Idle;
  }
  const double age = std::max(0.0, std::chrono::duration<double>(
      std::chrono::steady_clock::now() - latent_->received_at).count());
  const double dt = static_cast<double>(latent_->dt);
  const size_t last = latent_->frames - 1U;
  const auto slot = static_cast<size_t>(std::floor(age / dt));
  if (slot >= last && age - static_cast<double>(last) * dt > behavior_.reference_timeout) {
    return ReferenceMode::Idle;
  }
  latent_token_ = latent_->tokens.data() + std::min(slot, last) * wbc_teleop::kLatentValues;
  return ReferenceMode::Latent;
}

WbcTeleopRuntime::ReferenceMode WbcTeleopRuntime::select_mode()
{
  if (latent_ != nullptr) {
    return select_latent_mode();
  }
  // POSE uses only references produced after the operator asked for POSE, and
  // falls back to IDLE (the stand) while none is fresh, as the WBC server does.
  const bool operator_pose = teleop_->mode == TeleopSourceMode::Pose;
  if (active_steps_ < pose_hold_steps_) {
    // Entered in POSE: the stand first; POSE then starts from the references that
    // arrive after the hold, with its own heading epoch and crossfade.
    // A+X meanwhile only changes what follows the hold (the relay's mode then);
    // the hold itself is never shortened.
    if (operator_pose != teleop_was_pose_) {
      pending_hold_toggle_log_.store(operator_pose ? 1 : 2, std::memory_order_release);
    }
    pose_request_count_ = reference_->count;
    teleop_was_pose_ = operator_pose;
    return ReferenceMode::Idle;
  }
  if (operator_pose && !teleop_was_pose_) {
    pose_request_count_ = reference_->count;
  }
  teleop_was_pose_ = operator_pose;
  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - reference_->received_at).count();
  // Entering POSE needs a fresh reference; once in POSE, a gap up to
  // reference_hold_seconds keeps POSE on the last window.
  const double limit = last_mode_ == ReferenceMode::Pose ?
    std::max(behavior_.reference_timeout, behavior_.reference_hold_seconds) :
    behavior_.reference_timeout;
  const bool fresh = reference_->count > pose_request_count_ && age <= limit;
  if (operator_pose && fresh && last_mode_ == ReferenceMode::Pose) {
    if (age > behavior_.reference_timeout && !in_gap_) {
      in_gap_ = true;
      gaps_held_.fetch_add(1, std::memory_order_relaxed);
    } else if (age <= behavior_.reference_timeout) {
      in_gap_ = false;
    }
    const float age_ms = static_cast<float>(age * 1000.0);
    if (age_ms > max_reference_age_ms_.load(std::memory_order_relaxed)) {
      max_reference_age_ms_.store(age_ms, std::memory_order_relaxed);
    }
  }
  return operator_pose && fresh ? ReferenceMode::Pose : ReferenceMode::Idle;
}

void WbcTeleopRuntime::read_robot_state()
{
  for (size_t i = 0; i < wbc_teleop::kTeleopJoints; ++i) {
    robot_.q[i] = sensors_->joint_pos[controlled_joints_[i]];
    robot_.v[i] = sensors_->joint_vel[controlled_joints_[i]];
  }
  for (size_t i = 0; i < 3; ++i) {
    robot_.gyro[i] = sensors_->angular_velocity[i];
  }
  const auto & o = sensors_->orientation;
  robot_.orientation = {o.w(), o.x(), o.y(), o.z()};
}

void WbcTeleopRuntime::run_policy(ReferenceMode mode)
{
  const auto started = std::chrono::steady_clock::now();
  const float * input = nullptr;
  if (mode == ReferenceMode::Pose) {
    if (reference_->size != model_->reference_values()) {
      throw std::runtime_error("reference window does not match the model");
    }
    input = reference_->values.data();
  } else if (mode == ReferenceMode::Latent) {
    input = latent_token_;
  }
  ++active_steps_;
  const double ramp_steps =
    std::max(1.0, std::round(behavior_.ramp_seconds / behavior_.policy_dt));
  const double ramp = std::min(1.0, static_cast<double>(active_steps_) / ramp_steps);
  if (mode == ReferenceMode::Pose) {
    model_->set_reference_age(std::chrono::duration<double>(
        std::chrono::steady_clock::now() - reference_->received_at).count());
  }
  model_->step(robot_, mode, input, ramp, policy_target_);
  record_latent(mode);
  if (!trace_path_.empty()) {
    const size_t k = trace_count_.load(std::memory_order_relaxed);
    if (k < trace_.size()) {
      auto & row = trace_[k];
      row.t = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      row.mode = mode == ReferenceMode::Pose ? 1.0f : (mode == ReferenceMode::Latent ? 2.0f : 0.0f);
      std::copy(robot_.q.begin(), robot_.q.end(), row.q);
      std::copy(robot_.v.begin(), robot_.v.end(), row.v);
      std::copy(robot_.gyro.begin(), robot_.gyro.end(), row.gyro);
      for (int i = 0; i < 4; ++i) {
        row.quat[i] = static_cast<float>(robot_.orientation[i]);
      }
      std::copy(policy_target_.begin(), policy_target_.end(), row.policy_target);
      if (mode == ReferenceMode::Latent) {
        std::copy(input, input + wbc_teleop::kLatentValues, row.reference);
      } else if (reference_ != nullptr) {
        std::copy(reference_->values.begin(), reference_->values.end(), row.reference);
      }
    }
  }

  const float ms = std::chrono::duration<float, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  last_inference_ms_.store(ms, std::memory_order_relaxed);
  steps_since_flush_.fetch_add(1, std::memory_order_relaxed);
  if (ms > max_inference_ms_.load(std::memory_order_relaxed)) {
    max_inference_ms_.store(ms, std::memory_order_relaxed);
  }
}

bool WbcTeleopRuntime::shape_target(ReferenceMode mode)
{
  if (last_mode_ != ReferenceMode::None && mode != last_mode_) {
    crossfade_start_ = last_target_;
    crossfade_steps_ = 0;
    crossfade_total_ = static_cast<size_t>(
      std::round(behavior_.mode_transition_seconds / behavior_.policy_dt));
    pending_mode_log_.store(static_cast<int>(mode), std::memory_order_release);
  }
  last_mode_ = mode;

  // The robot command blends in over the entry transition; judge effort after it.
  const bool check_effort = behavior_.enforce_effort_limit &&
    active_steps_ * behavior_.policy_dt >= behavior_.action_transition.duration;
  const auto & limits = model_->joints();
  wbc_teleop::JointArray target = policy_target_;
  // MorphMimic guard startup (initial_offset): the live target plus the difference
  // between the measured entry posture and the first target, decaying to zero.
  if (startup_steps_ < startup_total_) {
    const float alpha = static_cast<float>(++startup_steps_) /
      static_cast<float>(startup_total_);
    for (size_t i = 0; i < target.size(); ++i) {
      if (startup_steps_ == 1) {
        startup_offset_[i] = entry_posture_[i] - target[i];
      }
      target[i] += (1.0f - alpha) * startup_offset_[i];
    }
  }
  if (crossfade_steps_ < crossfade_total_) {
    const float alpha = static_cast<float>(++crossfade_steps_) /
      static_cast<float>(crossfade_total_);
    const bool offset = behavior_.mode_transition.empty() ?
      model_->mode_transition() == wbc_teleop::ModeTransition::InitialOffset :
      behavior_.mode_transition == "initial_offset";
    for (size_t i = 0; i < target.size(); ++i) {
      if (offset) {
        if (crossfade_steps_ == 1) {
          crossfade_offset_[i] = crossfade_start_[i] - target[i];
        }
        target[i] += (1.0f - alpha) * crossfade_offset_[i];
      } else {
        target[i] = crossfade_start_[i] + alpha * (target[i] - crossfade_start_[i]);
      }
    }
  }
  for (size_t i = 0; i < target.size(); ++i) {
    if (behavior_.enforce_slew_limits) {
      const float step = static_cast<float>(behavior_.slew_rates[i] * behavior_.policy_dt);
      target[i] = std::clamp(target[i], last_target_[i] - step, last_target_[i] + step);
    }
    target[i] = std::clamp(target[i], limits.position_lower[i], limits.position_upper[i]);
    const float effort =
      limits.kp[i] * (target[i] - robot_.q[i]) - limits.kd[i] * robot_.v[i];
    if (check_effort && std::abs(effort) > limits.effort_limit[i]) {
      reject("estimated_effort", i, effort);
      return false;
    }
  }
  last_target_ = target;
  std::copy(target.begin(), target.end(), target_command_.position.begin());
  if (!trace_path_.empty()) {
    const size_t k = trace_count_.load(std::memory_order_relaxed);
    if (k < trace_.size()) {
      std::copy(target.begin(), target.end(), trace_[k].target);
      trace_count_.store(k + 1, std::memory_order_release);
    }
  }
  return true;
}

void WbcTeleopRuntime::record_latent(ReferenceMode mode)
{
  if (!latent_publisher_) {
    return;
  }
  if (!model_->latent_valid()) {
    return;  // e.g. MorphMimic's IDLE runs the packed graph: no exposed token
  }
  const float * token = model_->latent();
  const size_t k = latent_written_.load(std::memory_order_relaxed);
  auto & row = latent_rows_[k % kLatentRing];
  row.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  row.mode = mode;
  std::copy(token, token + model_->latent_size(), row.token.begin());
  latent_written_.store(k + 1, std::memory_order_release);
}

void WbcTeleopRuntime::publish_latents()
{
  if (!latent_publisher_) {
    return;
  }
  const size_t written = latent_written_.load(std::memory_order_acquire);
  if (written - latent_published_ > kLatentRing) {
    latent_published_ = written - kLatentRing;  // the flush stalled: the oldest are gone
  }
  for (; latent_published_ < written; ++latent_published_) {
    const auto & row = latent_rows_[latent_published_ % kLatentRing];
    latent_msg_.header.stamp = rclcpp::Time(row.stamp_ns, RCL_SYSTEM_TIME);
    latent_msg_.sequence = static_cast<uint32_t>(latent_published_ + 1);
    latent_msg_.mode = wbc_teleop::reference_mode_name(row.mode);
    std::copy_n(row.token.begin(), latent_msg_.token.size(), latent_msg_.token.begin());
    latent_publisher_->publish(latent_msg_);
  }
}

PolicyUpdateResult WbcTeleopRuntime::reject(const char * reason, size_t joint, float value)
{
  pending_rejection_joint_.store(joint, std::memory_order_relaxed);
  pending_rejection_value_.store(value, std::memory_order_relaxed);
  pending_rejection_.store(reason, std::memory_order_release);
  // Same budget and failsafe as a rejected policy action: hold, then damp.
  if (++consecutive_rejections_ >= kMaxConsecutiveRejections) {
    requests_->action_limit_exceeded = true;
  }
  return PolicyUpdateResult::TargetUnavailable;
}

PolicyUpdateResult WbcTeleopRuntime::request_loss_state(WbcTeleopLoss loss)
{
  requests_->state_name = behavior_.on_loss;
  has_requested_loss_state_ = true;
  pending_loss_log_.store(loss, std::memory_order_release);
  return PolicyUpdateResult::TargetUnavailable;
}

void WbcTeleopRuntime::flush_diagnostics()
{
  if (!trace_path_.empty()) {
    const size_t n = trace_count_.load(std::memory_order_acquire);
    if (n > trace_written_) {
      std::ofstream out(trace_path_, std::ios::binary | std::ios::app);
      out.write(reinterpret_cast<const char *>(&trace_[trace_written_]),
        static_cast<std::streamsize>((n - trace_written_) * sizeof(TraceRow)));
      trace_written_ = n;
    }
  }
  publish_latents();
  const auto & log = node_->get_logger();
  if (const int mode = pending_mode_log_.exchange(0, std::memory_order_acq_rel)) {
    RCLCPP_INFO(log, "[WbcTeleopRuntime] %s reference mode -> %s (%.1fs crossfade)",
      behavior_.name.c_str(),
      wbc_teleop::reference_mode_name(static_cast<wbc_teleop::ReferenceMode>(mode)),
      behavior_.mode_transition_seconds);
  }
  if (pending_checkpoint_mismatch_.exchange(false, std::memory_order_acq_rel)) {
    RCLCPP_WARN_THROTTLE(log, *node_->get_clock(), 2000,
      "[WbcTeleopRuntime] %s ignores latent commands of another checkpoint (this model: %s)",
      behavior_.name.c_str(), checkpoint_.c_str());
  }
  if (pending_latent_entry_log_.exchange(false, std::memory_order_acq_rel)) {
    RCLCPP_WARN(log,
      "[WbcTeleopRuntime] %s entered while latent commands stream: the decoder follows them "
      "at once", behavior_.name.c_str());
  }
  if (const char * reason = pending_rejection_.exchange(nullptr, std::memory_order_acq_rel)) {
    RCLCPP_WARN(log, "[WbcTeleopRuntime] %s rejected target: %s joint=%s value=%.3f",
      behavior_.name.c_str(), reason,
      model_->joints().joint_names[pending_rejection_joint_.load(
        std::memory_order_relaxed)].c_str(),
      static_cast<double>(pending_rejection_value_.load(std::memory_order_relaxed)));
  }
  if (pending_pose_entry_log_.exchange(false, std::memory_order_acq_rel)) {
    RCLCPP_WARN(log,
      "[WbcTeleopRuntime] %s entered while the operator is in POSE: the model's stand for "
      "%.1f s, then POSE (heading from the robot's then current one); the operator should "
      "stand still meanwhile",
      behavior_.name.c_str(), static_cast<double>(pose_hold_steps_) * behavior_.policy_dt);
  }
  if (const int toggle = pending_hold_toggle_log_.exchange(0, std::memory_order_acq_rel)) {
    RCLCPP_INFO(log,
      "[WbcTeleopRuntime] %s operator %s during the stand hold: %s",
      behavior_.name.c_str(), toggle == 1 ? "back in POSE" : "in IDLE",
      toggle == 1 ? "POSE after the hold" : "stays on the stand after the hold");
  }
  if (const float speed = pending_moving_entry_log_.exchange(0.0f, std::memory_order_acq_rel);
    speed > 0.0f)
  {
    RCLCPP_WARN(log,
      "[WbcTeleopRuntime] %s entered while the robot moves (fastest joint %.2f rad/s): "
      "stop in Velocity before selecting a teleop state",
      behavior_.name.c_str(), static_cast<double>(speed));
  }
  const auto loss = pending_loss_log_.exchange(WbcTeleopLoss::None, std::memory_order_acq_rel);
  if (loss != WbcTeleopLoss::None) {
    RCLCPP_WARN(log, "[WbcTeleopRuntime] %s ended: reason=%s -> %s (max policy step %.2f ms)",
      behavior_.name.c_str(), wbc_teleop_loss_name(loss), behavior_.on_loss.c_str(),
      static_cast<double>(max_inference_ms_.load(std::memory_order_relaxed)));
  }
  // While active, report the synchronous policy step once in a while.
  policy_steps_since_log_ += steps_since_flush_.exchange(0, std::memory_order_acq_rel);
  const auto now = std::chrono::steady_clock::now();
  if (policy_steps_since_log_ > 0 && now - last_timing_log_ > std::chrono::seconds(5)) {
    last_timing_log_ = now;
    policy_steps_since_log_ = 0;
    RCLCPP_INFO(log,
      "[WbcTeleopRuntime] %s policy step %.2f ms (max %.2f ms), synchronous in the RT loop; "
      "POSE reference age max %.0f ms, gaps held %d",
      behavior_.name.c_str(), static_cast<double>(last_inference_ms_.load()),
      static_cast<double>(max_inference_ms_.load()),
      static_cast<double>(max_reference_age_ms_.exchange(0.0f)), gaps_held_.exchange(0));
  }
}

}  // namespace ai_sapiens_sim2real
