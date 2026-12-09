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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_RUNTIME_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_RUNTIME_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <ai_sapiens_interfaces/msg/wbc_latent.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ai_sapiens_sim2real/config/wbc_teleop_behavior.hpp"
#include "ai_sapiens_sim2real/interfaces/policy_runtime_base.hpp"
#include "ai_sapiens_sim2real/policy/teleop_common.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"
#include "ai_sapiens_sim2real/shared_control_data.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief Whole-body teleoperation policy run inside sim2real.
 *
 * The device relay turns the headset into a reference window
 * (TeleopReferenceInput); the model (WbcTeleopModel: GR00T SONIC for
 * GEAR-SONIC, MorphMimic) adds what needs the robot and runs
 * synchronously on the policy tick, like every other sim2real policy.
 *
 * Per policy tick (50 Hz):
 *   - IDLE (operator not driving, or no fresh POSE reference): the model's stand.
 *   - POSE: the newest reference, heading fixed per POSE epoch by the model.
 *   - The action ramps over ramp_seconds after entry; IDLE <-> POSE switches
 *     reach the new target over mode_transition_seconds, by the model's method
 *     (crossfade, or the MorphMimic guard's decaying initial offset).
 *   - Targets are slew-limited per joint, clamped to the model's joint range,
 *     and checked against the actuator effort limit; violations hold the
 *     previous target and use the policy action-fault budget.
 * A policy step that throws (invalid input, non-finite action) requests on_loss.
 * Orientation is left to the mimic-state failsafe of the mode controller. The
 * operator session (teleop_source) ends the state: stale status, OFF, or a
 * new calibration request on_loss.
 *
 * Latent (SONIC models):
 *   - Every step's token goes out on latent_topic (WbcLatent), published by
 *     flush_diagnostics() from a preallocated ring, never on the RT thread.
 *   - input: latent states take external token chunks (WbcLatentCommand, a
 *     VLA) instead of the encoder: LATENT while a chunk of this checkpoint has
 *     a token for now (the last one held for reference_timeout), else IDLE.
 *     LATENT <-> IDLE switches blend like IDLE <-> POSE.
 *
 * Motion (SONIC models):
 *   - input: motion states play a generated robot motion (JointTrajectory windows,
 *     Motion Mamba) through the robot encoder: MOTION from the first window that
 *     arrives while the state runs, one frame per policy step, heading turned onto
 *     the robot's at the start. The last received frame holds for reference_timeout;
 *     then the motion is over (or its generator stalled) and the stand returns.
 */
class WbcTeleopRuntime : public PolicyRuntimeBase
{
public:
  WbcTeleopRuntime(
    rclcpp::Node::SharedPtr node, WbcTeleopBehavior behavior, SharedControlData * shared_data);

  void reset() override;
  void enter() override;
  PolicyUpdateResult update(const rclcpp::Duration & period) override;
  void flush_diagnostics() override;
  void set_active_behavior(const std::string &, const std::string &) override {}

  const JointCommand & target_command() const override {return target_command_;}
  const std::vector<size_t> & controlled_joints() const override {return controlled_joints_;}

  static constexpr size_t kMaxConsecutiveRejections = 6;

private:
  using ReferenceMode = wbc_teleop::ReferenceMode;

  const char * check_teleop_source() const;
  ReferenceMode select_mode();
  ReferenceMode select_latent_mode();
  ReferenceMode select_motion_mode();
  void fill_motion_window();
  void record_latent(ReferenceMode mode);
  void read_robot_state();
  void run_policy(ReferenceMode mode);
  bool shape_target(ReferenceMode mode);
  PolicyUpdateResult request_loss_state(const char * loss);
  PolicyUpdateResult reject(const char * reason, size_t joint, float value);

  rclcpp::Node::SharedPtr node_;
  WbcTeleopBehavior behavior_;
  std::unique_ptr<wbc_teleop::WbcTeleopModel> model_;

  const SensorData * sensors_;
  const TeleopSourceInput * teleop_;        // null: a latent state without a device
  const TeleopReferenceInput * reference_;  // operator states only
  const MotionReferenceInput * motion_{nullptr};  // input: motion only
  uint64_t motion_key_{0};                  // the motion being played, or last seen
  bool motion_active_{false};
  bool motion_ended_{false};                // this step: it finished or stalled
  size_t motion_frame_{0};                  // its frame for this policy step
  size_t motion_starved_steps_{0};          // steps held on its last received frame
  std::array<float, wbc_teleop::kMotionWindowValues> motion_window_{};
  const LatentCommandInput * latent_{nullptr};  // input: latent only
  const float * latent_token_{nullptr};     // this step's external token (LATENT)
  std::string checkpoint_;                  // the model's latent space ("" when it exposes none)
  uint64_t checkpoint_key_{0};
  uint64_t mismatch_count_{0};
  ModeRequests * requests_;
  BehaviorOutput * output_;

  std::vector<size_t> controlled_joints_;  // contract joint i -> robot joint index
  JointCommand target_command_;

  wbc_teleop::RobotState robot_;
  wbc_teleop::JointArray policy_target_{};
  wbc_teleop::JointArray last_target_{}, crossfade_start_{};
  wbc_teleop::JointArray entry_posture_{};
  // initial_offset: entry, and IDLE <-> POSE instead of the crossfade.
  DecayingOffset startup_offset_{wbc_teleop::kTeleopJoints};
  DecayingOffset mode_offset_{wbc_teleop::kTeleopJoints};

  double accumulated_{0.0};
  size_t active_steps_{0};
  // Steps of the model's stand after an entry in POSE (pose_entry_hold_seconds).
  size_t pose_hold_steps_{0};
  size_t crossfade_steps_{0};
  size_t crossfade_total_{0};
  ReferenceMode last_mode_{ReferenceMode::None};
  bool teleop_was_pose_{false};
  uint64_t pose_request_count_{0};
  uint32_t entry_calibration_id_{0};
  bool has_requested_loss_state_{false};
  size_t consecutive_rejections_{0};

  // Written on the RT thread, logged by flush_diagnostics().
  std::atomic<const char *> pending_loss_log_{nullptr};
  std::atomic<const char *> pending_rejection_{nullptr};
  std::atomic<size_t> pending_rejection_joint_{0};
  std::atomic<float> pending_rejection_value_{0.0f};
  std::atomic<int> pending_mode_log_{0};
  std::atomic<bool> pending_pose_entry_log_{false};
  // Fastest joint (rad/s) when entered while the robot moved; 0: it stood still.
  // The operator toggled IDLE/POSE during the stand hold: 1 POSE, 2 IDLE.
  std::atomic<int> pending_hold_toggle_log_{0};
  std::atomic<bool> pending_latent_entry_log_{false};
  std::atomic<bool> pending_checkpoint_mismatch_{false};
  std::atomic<float> last_inference_ms_{0.0f};
  std::atomic<float> max_inference_ms_{0.0f};
  // POSE reference gaps held on the last window (reference_hold_seconds).
  bool in_gap_{false};
  std::atomic<int> gaps_held_{0};
  std::atomic<float> max_reference_age_ms_{0.0f};
  std::atomic<size_t> steps_since_flush_{0};
  // flush_diagnostics() only (non-RT).
  size_t policy_steps_since_log_{0};

  // Debug trace (env WBC_TELEOP_TRACE=<file>): every policy step's inputs and targets,
  // kept in a preallocated buffer on the RT thread and appended to the file by
  // flush_diagnostics(). Off unless the variable is set.
  struct TraceRow
  {
    double t;
    float mode, q[23], v[23], gyro[3], quat[4], policy_target[23], target[23];
    float reference[wbc_teleop::kMaxReferenceValues];
  };
  std::string trace_path_;
  std::vector<TraceRow> trace_;
  std::atomic<size_t> trace_count_{0};
  size_t trace_written_{0};
  std::chrono::steady_clock::time_point last_timing_log_{};

  // Latent output: the RT thread fills the ring, flush_diagnostics() publishes.
  std::unique_ptr<LatentPublisher> latent_publisher_;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_RUNTIME_HPP_
