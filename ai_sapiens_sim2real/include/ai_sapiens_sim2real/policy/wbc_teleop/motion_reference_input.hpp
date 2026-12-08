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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MOTION_REFERENCE_INPUT_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MOTION_REFERENCE_INPUT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real
{

// A generated robot motion (kind wbc_teleop, input motion), for example from the
// Motion Mamba generator: 50 Hz frames of root orientation and joint positions,
// appended window by window as trajectory_msgs/JointTrajectory messages arrive.
// Validated off the RT thread; the storage is sized once, RT copies never allocate.
struct MotionReferenceInput
{
  static constexpr size_t kMaxFrames = 3000;  // 60 s
  // Root quaternion (w, x, y, z), then the joints in K1 hardware order.
  static constexpr size_t kFrameValues = 4 + wbc_teleop::kTeleopJoints;

  std::vector<float> values = std::vector<float>(kMaxFrames * kFrameValues);
  size_t frames{0};
  // wbc_teleop::checkpoint_key() of the message's header.frame_id: a new key is a
  // new motion, played from its first frame.
  uint64_t motion_key{0};
  // Advances once per accepted message.
  uint64_t count{0};
};

using MotionReferenceInputs = std::unordered_map<std::string, MotionReferenceInput>;

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MOTION_REFERENCE_INPUT_HPP_
