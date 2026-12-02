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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__TELEOP_REFERENCE_INPUT_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__TELEOP_REFERENCE_INPUT_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real
{

// Latest operator reference window from a device relay (/lerobot/k1/smpl_reference),
// already validated off the RT thread. Fixed size: RT copies never allocate.
// The newest POSE window of a device relay, without its metadata. The layout
// is the model's: SONIC (smpl_reference) 720 joint positions, 40 root
// quaternions, 20 wrist values; MorphMimic (human_reference) 10 x 24 x 7.
struct TeleopReferenceInput
{
  std::array<float, wbc_teleop::kMaxReferenceValues> values{};
  size_t size{0};
  // Advances once per accepted reference; consumers compare it to detect new data.
  uint64_t count{0};
  std::chrono::steady_clock::time_point received_at{};
};

using TeleopReferenceInputs = std::unordered_map<std::string, TeleopReferenceInput>;

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__TELEOP_REFERENCE_INPUT_HPP_
