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
// Author: Woojin Wie

#ifndef AI_SAPIENS_SIM2REAL__POLICY__GPU_INFERENCE_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__GPU_INFERENCE_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace ai_sapiens_sim2real
{

struct GpuWakeOptions
{
  // Run a tiny engine ahead of each policy step to avoid the Jetson GPU wake-up latency.
  bool enabled{true};
  // SCHED_FIFO priority for the wake-up thread; 0 keeps normal scheduling.
  int priority{0};
};

class GpuInference
{
public:
  virtual ~GpuInference() = default;
  virtual void run(
    const std::unordered_map<std::string, std::vector<float>> & inputs,
    std::vector<float> & output) = 0;
  // Non-blocking hint from the realtime thread that run() follows within one control period.
  virtual void prepare() {}
};

using CreateGpuInference = GpuInference * (*)(
  const std::string &, const std::vector<std::string> &,
  const std::vector<std::vector<int64_t>> &, const std::string &, const std::vector<int64_t> &,
  const GpuWakeOptions &);

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__GPU_INFERENCE_HPP_
