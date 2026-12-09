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

#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "ai_sapiens_sim2real/policy/policy_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{

WbcTeleopRuntime::WbcTeleopRuntime(
  rclcpp::Node::SharedPtr node, WbcTeleopBehavior behavior, SharedControlData * shared_data)
: node_(std::move(node)),
  behavior_(std::move(behavior)),
  model_(wbc_teleop::make_wbc_teleop_model(behavior_, inference_options(*node_))),
  sensors_(&shared_data->sensors),
  teleop_(behavior_.teleop_source.empty() ?
    nullptr : &shared_data->teleop_sources.at(behavior_.teleop_source)),
  reference_(behavior_.input != "operator" ?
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
  if (behavior_.input == "motion") {
    motion_ = &shared_data->motion_references[behavior_.reference_topic];
  }
  if (!behavior_.latent_topic.empty() && model_->latent() != nullptr) {
    latent_publisher_ = std::make_unique<LatentPublisher>(
      *node_, behavior_.latent_topic, behavior_.name, checkpoint_, model_->latent_size());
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

void WbcTeleopRuntime::reset()
{
  model_->reset();
  active_steps_ = 0;
  crossfade_steps_ = crossfade_total_ = 0;
  mode_offset_.clear();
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
  // A motion received before entry is not played: only one that starts afterwards.
  motion_active_ = motion_ended_ = false;
  motion_key_ = motion_ != nullptr ? motion_->motion_key : 0U;
  read_robot_state();
  last_target_ = robot_.q;  // slew limiting starts from the measured posture
  entry_posture_ = robot_.q;
  startup_offset_.start(entry_posture_.data(), behavior_.startup == "initial_offset" ?
    static_cast<size_t>(std::round(behavior_.startup_seconds / behavior_.policy_dt)) : 0U);
  std::fill(output_->feedforward.begin(), output_->feedforward.end(), 0.0f);
}

PolicyUpdateResult WbcTeleopRuntime::update(const rclcpp::Duration & period)
{
  if (has_requested_loss_state_) {
    return PolicyUpdateResult::TargetUnavailable;
  }
  if (const char * loss = check_teleop_source()) {
    return request_loss_state(loss);
  }
  accumulated_ += period.seconds();
  if (accumulated_ < behavior_.policy_dt) {
    // As PolicyRuntime: wake the GPU one control period before the next policy step.
    if (accumulated_ + period.seconds() >= behavior_.policy_dt) {
      model_->prepare();
    }
    return PolicyUpdateResult::Skipped;  // the last target stays in effect
  }
  accumulated_ = std::fmod(accumulated_, behavior_.policy_dt);

  const auto mode = select_mode();
  if (motion_ended_ && behavior_.exit_after_motion) {
    // The last target (the motion's last frame) holds until on_loss takes over.
    return request_loss_state("motion_ended");
  }
  try {
    read_robot_state();
    run_policy(mode);
  } catch (const std::exception &) {
    // Invalid input or a model fault (non-finite action): the teleoperation policy
    // cannot drive the robot; on_loss (Velocity) can, where Damping would drop it.
    return request_loss_state("policy_fault");
  }
  if (!shape_target(mode)) {
    return PolicyUpdateResult::TargetUnavailable;
  }
  consecutive_rejections_ = 0;
  return PolicyUpdateResult::TargetReady;
}

const char * WbcTeleopRuntime::check_teleop_source() const
{
  // A latent state has no operator device.
  return teleop_ == nullptr ? nullptr : teleop_session_loss(*teleop_, entry_calibration_id_);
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

WbcTeleopRuntime::ReferenceMode WbcTeleopRuntime::select_motion_mode()
{
  if (motion_->frames == 0U) {
    return ReferenceMode::Idle;
  }
  if (motion_->motion_key != motion_key_) {
    motion_key_ = motion_->motion_key;
    motion_active_ = true;
    motion_frame_ = motion_starved_steps_ = 0U;
    if (last_mode_ == ReferenceMode::Motion) {
      // Replaces a running motion: one stand step, so the model starts a new
      // heading epoch and the mode blend carries the robot into the new motion.
      return ReferenceMode::Idle;
    }
  } else if (!motion_active_) {
    return ReferenceMode::Idle;
  } else if (motion_frame_ + 1U < motion_->frames) {
    ++motion_frame_;
    motion_starved_steps_ = 0U;
  } else if (static_cast<double>(++motion_starved_steps_) * behavior_.policy_dt >
    behavior_.reference_timeout)
  {
    motion_active_ = false;  // finished, or its generator stalled: not resumed
    motion_ended_ = true;
    return ReferenceMode::Idle;
  }
  return ReferenceMode::Motion;
}

void WbcTeleopRuntime::fill_motion_window()
{
  // The frame for now and nine more 0.1 s apart; past the received frames the last
  // one repeats. Velocities are the reference's own central differences.
  constexpr size_t joints = wbc_teleop::kTeleopJoints;
  constexpr size_t width = MotionReferenceInput::kFrameValues;
  const size_t last = motion_->frames - 1U;
  const float * frames = motion_->values.data();
  float * roots = motion_window_.data();
  float * q = roots + 4U * wbc_teleop::kMotionWindowFrames;
  float * v = q + joints * wbc_teleop::kMotionWindowFrames;
  for (size_t t = 0; t < wbc_teleop::kMotionWindowFrames; ++t) {
    const size_t i = std::min(motion_frame_ + t * wbc_teleop::kMotionFrameStride, last);
    const size_t before = i > 0U ? i - 1U : i, after = std::min(i + 1U, last);
    const float span = static_cast<float>(static_cast<double>(after - before) *
      behavior_.policy_dt);
    std::copy_n(frames + i * width, 4U, roots + 4U * t);
    for (size_t j = 0; j < joints; ++j) {
      q[t * joints + j] = frames[i * width + 4U + j];
      v[t * joints + j] = after == before ? 0.0f :
        (frames[after * width + 4U + j] - frames[before * width + 4U + j]) / span;
    }
  }
}

WbcTeleopRuntime::ReferenceMode WbcTeleopRuntime::select_mode()
{
  if (latent_ != nullptr) {
    return select_latent_mode();
  }
  if (motion_ != nullptr) {
    return select_motion_mode();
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
  } else if (mode == ReferenceMode::Motion) {
    fill_motion_window();
    input = motion_window_.data();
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
      row.mode = mode == ReferenceMode::Pose ? 1.0f : (mode == ReferenceMode::Latent ? 2.0f :
        (mode == ReferenceMode::Motion ? 3.0f : 0.0f));
      std::copy(robot_.q.begin(), robot_.q.end(), row.q);
      std::copy(robot_.v.begin(), robot_.v.end(), row.v);
      std::copy(robot_.gyro.begin(), robot_.gyro.end(), row.gyro);
      for (int i = 0; i < 4; ++i) {
        row.quat[i] = static_cast<float>(robot_.orientation[i]);
      }
      std::copy(policy_target_.begin(), policy_target_.end(), row.policy_target);
      if (mode == ReferenceMode::Latent) {
        std::copy(input, input + wbc_teleop::kLatentValues, row.reference);
      } else if (mode == ReferenceMode::Motion) {
        std::copy(motion_window_.begin(), motion_window_.end(), row.reference);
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
    const auto steps = static_cast<size_t>(
      std::round(behavior_.mode_transition_seconds / behavior_.policy_dt));
    const bool offset = behavior_.mode_transition.empty() ?
      model_->mode_transition() == wbc_teleop::ModeTransition::InitialOffset :
      behavior_.mode_transition == "initial_offset";
    if (offset) {
      mode_offset_.start(last_target_.data(), steps);
    } else {
      crossfade_start_ = last_target_;
      crossfade_steps_ = 0;
      crossfade_total_ = steps;
    }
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
  startup_offset_.apply(target.data());
  mode_offset_.apply(target.data());
  if (crossfade_steps_ < crossfade_total_) {
    const float alpha = static_cast<float>(++crossfade_steps_) /
      static_cast<float>(crossfade_total_);
    for (size_t i = 0; i < target.size(); ++i) {
      target[i] = crossfade_start_[i] + alpha * (target[i] - crossfade_start_[i]);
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
  // MorphMimic's IDLE runs the packed graph: no exposed token then.
  if (latent_publisher_ && model_->latent_valid()) {
    latent_publisher_->record(model_->latent(), wbc_teleop::reference_mode_name(mode));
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

PolicyUpdateResult WbcTeleopRuntime::request_loss_state(const char * loss)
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
      if (n == trace_.size()) {
        RCLCPP_WARN(node_->get_logger(),
          "[WbcTeleopRuntime] %s trace is full (%zu steps): later steps are not recorded",
          behavior_.name.c_str(), n);
      }
    }
  }
  if (latent_publisher_) {
    latent_publisher_->publish();
  }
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
  if (const char * loss = pending_loss_log_.exchange(nullptr, std::memory_order_acq_rel)) {
    RCLCPP_WARN(log, "[WbcTeleopRuntime] %s ended: reason=%s -> %s (max policy step %.2f ms)",
      behavior_.name.c_str(), loss, behavior_.on_loss.c_str(),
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
