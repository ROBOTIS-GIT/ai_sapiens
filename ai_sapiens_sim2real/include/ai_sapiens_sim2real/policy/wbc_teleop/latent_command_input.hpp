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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__LATENT_COMMAND_INPUT_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__LATENT_COMMAND_INPUT_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real
{

// The newest external token chunk (ai_sapiens_interfaces/WbcLatentCommand),
// validated off the RT thread. Fixed size: RT copies never allocate.
struct LatentCommandInput
{
  std::array<float, wbc_teleop::kMaxLatentFrames * wbc_teleop::kLatentValues> tokens{};
  size_t frames{0};
  float dt{0.02f};
  // wbc_teleop::checkpoint_key() of the message's checkpoint: compared on the RT
  // thread without strings.
  uint64_t checkpoint_key{0};
  // Advances once per accepted chunk.
  uint64_t count{0};
  std::chrono::steady_clock::time_point received_at{};
};

using LatentCommandInputs = std::unordered_map<std::string, LatentCommandInput>;

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__LATENT_COMMAND_INPUT_HPP_
