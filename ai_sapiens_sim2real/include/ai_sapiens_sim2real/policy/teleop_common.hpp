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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__TELEOP_COMMON_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__TELEOP_COMMON_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ai_sapiens_interfaces/msg/wbc_latent.hpp"

// Shared by the teleoperation runtimes (WbcTeleopRuntime, OperatorSessionRuntime).
namespace ai_sapiens_sim2real
{

/**
 * @brief initial_offset: a posture difference added to a live target, decaying to zero.
 *
 * start() names the posture to leave; the first apply() takes its difference to the
 * live target, and every apply() adds what is left of it (linear over `steps`).
 * Sized at construction: start() and apply() do not allocate.
 */
class DecayingOffset
{
public:
  explicit DecayingOffset(size_t joints)
  : from_(joints), offset_(joints) {}

  void start(const float * from, size_t steps)
  {
    std::copy_n(from, from_.size(), from_.begin());
    step_ = 0;
    total_ = steps;
  }
  void clear() {step_ = total_ = 0;}
  bool active() const {return step_ < total_;}

  void apply(float * target)
  {
    if (!active()) {
      return;
    }
    const float left = 1.0f - static_cast<float>(++step_) / static_cast<float>(total_);
    for (size_t i = 0; i < offset_.size(); ++i) {
      if (step_ == 1) {
        offset_[i] = from_[i] - target[i];
      }
      target[i] += left * offset_[i];
    }
  }

private:
  std::vector<float> from_, offset_;
  size_t step_{0}, total_{0};
};

/**
 * @brief Publishes a policy's per-step latent (WbcLatent) off the RT thread.
 *
 * record() copies the token into a preallocated ring on the RT thread; publish()
 * (flush_diagnostics) sends what was recorded since its last call.
 */
class LatentPublisher
{
public:
  static constexpr size_t kMaxValues = 64;  // largest token (SONIC)
  static constexpr size_t kRing = 128;      // 2.5 s of 50 Hz steps

  LatentPublisher(
    rclcpp::Node & node, const std::string & topic, const std::string & state,
    const std::string & checkpoint, size_t values)
  : publisher_(node.create_publisher<ai_sapiens_interfaces::msg::WbcLatent>(
        topic, rclcpp::QoS(50)))
  {
    msg_.state = state;
    msg_.checkpoint = checkpoint;
    msg_.token.resize(std::min(values, kMaxValues));
  }

  // `mode` must be a string literal (kept by pointer).
  void record(const float * token, const char * mode)
  {
    const size_t k = written_.load(std::memory_order_relaxed);
    auto & row = rows_[k % kRing];
    row.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    row.mode = mode;
    std::copy_n(token, msg_.token.size(), row.token.begin());
    written_.store(k + 1, std::memory_order_release);
  }

  void publish()
  {
    const size_t written = written_.load(std::memory_order_acquire);
    if (written - published_ > kRing) {
      published_ = written - kRing;  // the flush stalled: the oldest are gone
    }
    for (; published_ < written; ++published_) {
      const auto & row = rows_[published_ % kRing];
      msg_.header.stamp = rclcpp::Time(row.stamp_ns, RCL_SYSTEM_TIME);
      msg_.sequence = static_cast<uint32_t>(published_ + 1);
      msg_.mode = row.mode;
      std::copy_n(row.token.begin(), msg_.token.size(), msg_.token.begin());
      publisher_->publish(msg_);
    }
  }

private:
  struct Row
  {
    int64_t stamp_ns{0};
    const char * mode{""};
    std::array<float, kMaxValues> token{};
  };
  rclcpp::Publisher<ai_sapiens_interfaces::msg::WbcLatent>::SharedPtr publisher_;
  ai_sapiens_interfaces::msg::WbcLatent msg_;
  std::array<Row, kRing> rows_{};
  std::atomic<size_t> written_{0};
  size_t published_{0};
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__TELEOP_COMMON_HPP_
