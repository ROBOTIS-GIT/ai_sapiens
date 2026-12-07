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
// Author: Woojin Wie, Kiwoong Park

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "gtest/gtest.h"

using ai_sapiens_sim2real::InferenceOptions;
using ai_sapiens_sim2real::OnnxInference;

namespace
{
const InferenceOptions kCpu{"cpu"};

// The fixture policy copies observation elements 2 and 3 to its two actions.
std::unordered_map<std::string, std::vector<float>> fixture_inputs()
{
  std::unordered_map<std::string, std::vector<float>> inputs{{"obs", std::vector<float>(21)}};
  inputs.at("obs")[2] = 0.5F;
  inputs.at("obs")[3] = -0.25F;
  return inputs;
}

const std::vector<float> kFixtureAction{0.5F, -0.25F};

std::vector<std::filesystem::path> plans(const std::filesystem::path & dir)
{
  std::vector<std::filesystem::path> found;
  for (const auto & entry : std::filesystem::directory_iterator(dir)) {
    if (entry.path().extension() == ".plan") {
      found.push_back(entry.path());
    }
  }
  return found;
}
}  // namespace

TEST(InferenceDevice, RejectsUnknownDevice)
{
  EXPECT_THROW(OnnxInference(POLICY_FIXTURE, {"cuda0"}), std::invalid_argument);
}

TEST(InferenceDevice, ExplicitCpuAndDefaultPreservePolicyContract)
{
  OnnxInference cpu(POLICY_FIXTURE, kCpu);
  OnnxInference preferred(POLICY_FIXTURE);
  EXPECT_FALSE(cpu.using_gpu());
  // Set in hardware acceptance runs to distinguish genuine GPU execution from fallback.
  if (const char * expected = std::getenv("AI_SAPIENS_TEST_DEVICE")) {
    EXPECT_EQ(preferred.using_gpu(), std::string(expected) == "gpu");
  }
  auto inputs = fixture_inputs();
  EXPECT_EQ(cpu.run(inputs), kFixtureAction);
  EXPECT_EQ(preferred.run(inputs), cpu.get_action());
  inputs.at("obs").pop_back();
  EXPECT_THROW(preferred.run(inputs), std::runtime_error);
  inputs.clear();
  EXPECT_THROW(preferred.run(inputs), std::runtime_error);
}

TEST(InferenceDevice, PrepareKeepsPolicyContract)
{
  OnnxInference cpu(POLICY_FIXTURE, kCpu);
  OnnxInference preferred(POLICY_FIXTURE);
  auto inputs = fixture_inputs();
  // Repeated hints collapse into one wake-up and never change results.
  cpu.prepare();
  preferred.prepare();
  preferred.prepare();
  EXPECT_EQ(cpu.run(inputs), kFixtureAction);
  EXPECT_EQ(preferred.run(inputs), cpu.get_action());
}

TEST(InferenceDevice, DisabledWakeupKeepsPolicyContract)
{
  OnnxInference preferred(POLICY_FIXTURE, {"gpu", 0, false});
  auto inputs = fixture_inputs();
  preferred.prepare();
  EXPECT_EQ(preferred.run(inputs), kFixtureAction);
}

TEST(InferenceDevice, PrioritizedWorkersKeepPolicyContract)
{
  // Without CAP_SYS_NICE the workers keep normal priority and inference is unchanged.
  OnnxInference cpu(POLICY_FIXTURE, {"cpu", 1});
  auto inputs = fixture_inputs();
  EXPECT_EQ(cpu.run(inputs), kFixtureAction);
}

TEST(InferenceDevice, NonFiniteObservationKeepsDevice)
{
  OnnxInference preferred(POLICY_FIXTURE);
  const bool gpu = preferred.using_gpu();
  auto inputs = fixture_inputs();
  inputs.at("obs")[0] = std::numeric_limits<float>::quiet_NaN();
  // CPU agrees the action is invalid, so the observation is at fault, not the GPU engine.
  const auto action = preferred.run(inputs);
  EXPECT_FALSE(std::isfinite(action[0]) && std::isfinite(action[1]));
  EXPECT_EQ(preferred.using_gpu(), gpu);
}

// Points the TensorRT cache at a scratch directory for one test.
class ScratchCache
{
public:
  ScratchCache()
  : root_(std::filesystem::temp_directory_path() /
      ("ai_sapiens_plan_test_" + std::to_string(getpid())))
  {
    if (const char * previous = std::getenv("XDG_CACHE_HOME")) {
      previous_ = previous;
    }
    std::filesystem::remove_all(root_);
    std::filesystem::create_directories(root_);
    setenv("XDG_CACHE_HOME", (root_ / "cache").c_str(), 1);
  }
  ~ScratchCache()
  {
    previous_.empty() ? unsetenv("XDG_CACHE_HOME") :
    setenv("XDG_CACHE_HOME", previous_.c_str(), 1);
    std::filesystem::remove_all(root_);
  }
  const std::filesystem::path & root() const {return root_;}
  std::filesystem::path plans() const {return root_ / "cache/ai_sapiens_sim2real/tensorrt";}

private:
  std::filesystem::path root_;
  std::string previous_;
};

TEST(InferenceDevice, RebuiltModelReplacesItsCachedPlan)
{
  namespace fs = std::filesystem;
  ScratchCache scratch;
  const auto model = scratch.root() / "policy.onnx";
  fs::copy_file(POLICY_FIXTURE, model);
  if (!OnnxInference(model.string()).using_gpu()) {
    GTEST_SKIP() << "TensorRT backend unavailable";
  }
  const auto original = plans(scratch.plans());
  ASSERT_EQ(original.size(), 1U);
  const auto other = scratch.plans() / "0000000000000000-other.plan";
  std::ofstream(other) << "other model";
  // Appending a doc_string field keeps the ONNX valid but changes its cache key.
  std::ofstream(model, std::ios::binary | std::ios::app) << std::string("\x32\x01x", 3);
  EXPECT_TRUE(OnnxInference(model.string()).using_gpu());
  EXPECT_EQ(plans(scratch.plans()).size(), 2U);
  EXPECT_FALSE(fs::exists(original.front()));
  EXPECT_TRUE(fs::exists(other));
}
