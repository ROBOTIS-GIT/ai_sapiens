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

#ifndef POLICY__TENSORRT__ENGINE_CACHE_HPP_
#define POLICY__TENSORRT__ENGINE_CACHE_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "NvInfer.h"  // NOLINT(build/include_subdir)

namespace ai_sapiens_sim2real
{

// Throws for ONNX models that must stay on ONNX Runtime.
void require_tensorrt_support(const std::string & model);

using BuildPlan = std::function<std::unique_ptr<nvinfer1::IHostMemory>()>;
std::unique_ptr<nvinfer1::ICudaEngine> load_engine(
  const std::string & model, const std::string & target, nvinfer1::IRuntime & runtime,
  const BuildPlan & build);

}  // namespace ai_sapiens_sim2real
#endif  // POLICY__TENSORRT__ENGINE_CACHE_HPP_
