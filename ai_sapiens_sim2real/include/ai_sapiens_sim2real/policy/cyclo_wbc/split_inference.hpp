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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__SPLIT_INFERENCE_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__SPLIT_INFERENCE_HPP_

#include <array>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief Cyclo-BFM's exported policy split at its latent, as MorphMimic 204 runs.
 *
 * human_encoder.onnx (observations[2434] -> z32) then decoder.onnx (z32 and the
 * observation's ten 75-value sensor frames -> actions[23]): the same weights as the
 * packed policy.onnx (checked against it at load), one policy step, and the z32 the
 * decoder ran on is available afterwards (published as WbcLatent; a decoder that
 * takes external latents can follow).
 */
class CycloSplitInference
{
public:
  static constexpr size_t kLatent = 32;
  static constexpr size_t kHistory = 750;

  CycloSplitInference(
    const std::filesystem::path & encoder, const std::filesystem::path & decoder,
    const std::filesystem::path & packed, const InferenceOptions & options);

  std::vector<float> run(std::unordered_map<std::string, std::vector<float>> & obs);
  const std::array<float, kLatent> & latent() const {return latent_;}
  const std::string & checkpoint() const {return checkpoint_;}

private:
  std::vector<float> run_split(
    OnnxInference & encoder, OnnxInference & decoder, const std::vector<float> & x);

  OnnxInference encoder_, decoder_;
  std::string encoder_input_, latent_input_, history_input_, checkpoint_;
  std::unordered_map<std::string, std::vector<float>> encoder_obs_, decoder_obs_;
  std::array<float, kLatent> latent_{};
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__CYCLO_WBC__SPLIT_INFERENCE_HPP_
