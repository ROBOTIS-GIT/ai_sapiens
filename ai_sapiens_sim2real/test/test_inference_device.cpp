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
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "gtest/gtest.h"

using ai_sapiens_sim2real::OnnxInference;

TEST(InferenceDevice, RejectsUnknownDevice)
{
  EXPECT_THROW(OnnxInference(POLICY_FIXTURE, "cuda0"), std::invalid_argument);
}

TEST(InferenceDevice, ExplicitCpuAndDefaultPreservePolicyContract)
{
  OnnxInference cpu(POLICY_FIXTURE, "cpu");
  OnnxInference preferred(POLICY_FIXTURE);
  EXPECT_FALSE(cpu.using_gpu());
  // Set in hardware acceptance runs to distinguish genuine GPU execution from fallback.
  if (const char * expected = std::getenv("AI_SAPIENS_TEST_DEVICE")) {
    EXPECT_EQ(preferred.using_gpu(), std::string(expected) == "gpu");
  }
  std::unordered_map<std::string, std::vector<float>> inputs{{"obs", std::vector<float>(21)}};
  inputs.at("obs")[2] = 0.5F;
  inputs.at("obs")[3] = -0.25F;
  EXPECT_EQ(cpu.run(inputs), (std::vector<float>{0.5F, -0.25F}));
  EXPECT_EQ(preferred.run(inputs), cpu.get_action());
  inputs.at("obs").pop_back();
  EXPECT_THROW(preferred.run(inputs), std::runtime_error);
  inputs.clear();
  EXPECT_THROW(preferred.run(inputs), std::runtime_error);
}

TEST(InferenceDevice, PrepareKeepsPolicyContract)
{
  OnnxInference cpu(POLICY_FIXTURE, "cpu");
  OnnxInference preferred(POLICY_FIXTURE);
  std::unordered_map<std::string, std::vector<float>> inputs{{"obs", std::vector<float>(21)}};
  inputs.at("obs")[2] = 0.5F;
  inputs.at("obs")[3] = -0.25F;
  // Repeated hints collapse into one wake-up and never change results.
  cpu.prepare();
  preferred.prepare();
  preferred.prepare();
  EXPECT_EQ(cpu.run(inputs), (std::vector<float>{0.5F, -0.25F}));
  EXPECT_EQ(preferred.run(inputs), cpu.get_action());
}
