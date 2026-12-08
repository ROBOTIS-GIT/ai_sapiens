// SPDX-License-Identifier: Apache-2.0
#ifndef AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__HUMAN_OBSERVATION_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__HUMAN_OBSERVATION_HPP_

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include "ai_sapiens_interfaces/msg/cyclo_wbc_human_command.hpp"
#include "ai_sapiens_interfaces/msg/cyclo_wbc_full_body_command.hpp"
#include "ai_sapiens_interfaces/msg/cyclo_wbc_preview_command.hpp"
#include "ai_sapiens_sim2real/config/sim2real_config.hpp"
#include "ai_sapiens_sim2real/observation/observation_history_buffer.hpp"
#include "ai_sapiens_sim2real/observation/policy_observation.hpp"
#include "ai_sapiens_sim2real/shared_control_data.hpp"

namespace ai_sapiens_sim2real
{
class CycloHumanObservation final : public PolicyObservation
{
public:
  CycloHumanObservation(
    rclcpp::Node::SharedPtr node, const Sim2RealConfig & config,
    const std::vector<std::string> & joints, const SharedControlData * data);
  bool available() override;
  // Largest capture age compute() used since the last call (non-RT diagnostics).
  float take_max_age_ms() {return max_age_ms_.exchange(0.0f, std::memory_order_relaxed);}
  void reset() override
  {
    history_.reset();
    if (preview_) {alignment_yaw_.reset();}
  }
  std::vector<float> compute() override;
  void reject_latest() override
  {
    if (history_.reject_latest() && preview_) {alignment_yaw_ = previous_alignment_;}
  }
  size_t get_observation_size() const override {return preview_ ? 2434 : 750 + 5 * frame_width_;}
  std::string input_name() const override {return "observations";}
  std::vector<ObservationSlice> layout() const override
  {
    if (preview_) {
      return {{"sensors", 0, 75, 10, 75}, {"human_poses", 750, 168, 10, 168},
        {"robot_torso_wxyz", 2430, 4, 1, 4}};
    }
    return {{"sensors", 0, 75, 10, 75}, {"human_command", 750, frame_width_, 5, frame_width_}};
  }

private:
  using Message = ai_sapiens_interfaces::msg::CycloWbcHumanCommand;
  struct Sample
  {
    builtin_interfaces::msg::Time stamp;
    bool valid{false};
    std::array<float, 1680> command{};
    std::chrono::steady_clock::time_point received;
  };
  // Accessed only by the subscription's mutually exclusive callback.
  int64_t last_capture_ns_{0};
  std::chrono::steady_clock::time_point last_received_{};
  // Only read/written by the policy inference thread.
  int64_t last_used_capture_ns_{0};
  std::chrono::steady_clock::time_point first_used_at_{};
  std::atomic<float> max_age_ms_{0.0f};
  bool fresh(const Sample & sample) const;
  std::chrono::nanoseconds age(const Sample & sample) const;
  rclcpp::Clock::SharedPtr clock_;
  const SharedControlData * data_;
  std::vector<size_t> joints_;
  std::vector<float> defaults_;
  ObservationHistoryBuffer history_{75, 10};
  realtime_tools::RealtimeBuffer<Sample> latest_;
  bool preview_{false};
  size_t waist_index_{0};
  std::optional<float> alignment_yaw_, previous_alignment_;
  size_t frame_width_{17};
  rclcpp::SubscriptionBase::SharedPtr subscription_;
};
}  // namespace ai_sapiens_sim2real
#endif  // AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__HUMAN_OBSERVATION_HPP_
