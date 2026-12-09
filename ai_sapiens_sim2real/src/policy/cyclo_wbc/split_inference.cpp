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

#include "ai_sapiens_sim2real/policy/cyclo_wbc/split_inference.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

#include "ai_sapiens_sim2real/policy/wbc_teleop/morph_core.hpp"

namespace ai_sapiens_sim2real
{

CycloSplitInference::CycloSplitInference(
  const std::filesystem::path & encoder, const std::filesystem::path & decoder,
  const std::filesystem::path & packed, const InferenceOptions & options)
: encoder_(encoder.string(), options), decoder_(decoder.string(), options)
{
  const auto & enc_names = encoder_.get_input_names();
  if (enc_names.size() != 1U || encoder_.get_output_size() != static_cast<int64_t>(kLatent)) {
    throw std::runtime_error(encoder.string() + ": expected observations -> 32 latent values");
  }
  encoder_input_ = enc_names.front();
  const auto & names = decoder_.get_input_names();
  const auto & sizes = decoder_.get_input_sizes();
  for (size_t i = 0; i < names.size(); ++i) {
    if (sizes[i] == static_cast<int64_t>(kLatent)) {
      latent_input_ = names[i];
    } else if (sizes[i] == static_cast<int64_t>(kHistory)) {
      history_input_ = names[i];
    }
  }
  if (latent_input_.empty() || history_input_.empty() || decoder_.get_output_size() != 23) {
    throw std::runtime_error(decoder.string() + ": expected (z32, history 750) -> 23 actions");
  }
  encoder_obs_[encoder_input_].resize(static_cast<size_t>(encoder_.get_input_sizes().front()));
  decoder_obs_[latent_input_].resize(kLatent);
  decoder_obs_[history_input_].resize(kHistory);
  checkpoint_ = wbc_teleop::file_sha256(encoder).substr(0, 16) + "@cyclo_bfm";

  // Same actions as the packed export, on random observations (the decoder's
  // normalization included), before any RT step uses the split. This is a check of
  // the files, so it runs on CPU: TensorRT builds each graph on its own and rounds
  // differently by more than the tolerance. What the active device adds is reported.
  InferenceOptions cpu = options;
  cpu.device = "cpu";
  OnnxInference reference(packed.string(), cpu);
  OnnxInference cpu_encoder(encoder.string(), cpu), cpu_decoder(decoder.string(), cpu);
  float device_error = 0.0f;
  std::mt19937 rng(7);
  std::normal_distribution<float> noise(0.0f, 0.3f);
  std::unordered_map<std::string, std::vector<float>> obs{
    {reference.get_input_names().front(), std::vector<float>(encoder_obs_[encoder_input_].size())}};
  for (int k = 0; k < 8; ++k) {
    for (auto & v : obs.begin()->second) {
      v = noise(rng);
    }
    const auto a = reference.run(obs);
    const auto b = run_split(cpu_encoder, cpu_decoder, obs.begin()->second);
    const auto live = run_split(encoder_, decoder_, obs.begin()->second);
    for (size_t j = 0; j < a.size(); ++j) {
      if (!(std::abs(a[j] - b[j]) <= 1e-4f)) {
        throw std::runtime_error(encoder.parent_path().string() +
                ": split encoder/decoder differ from the exported policy");
      }
      device_error = std::max(device_error, std::abs(a[j] - live[j]));
    }
  }
  std::cout << "[CycloSplitInference] split on the active device differs from the CPU "
            << "export by at most " << device_error << " (raw action)" << std::endl;
  if (!(device_error <= 0.1f)) {
    throw std::runtime_error(encoder.parent_path().string() +
            ": the split on the active inference device does not reproduce the export");
  }
}

std::vector<float> CycloSplitInference::run(
  std::unordered_map<std::string, std::vector<float>> & obs)
{
  return run_split(encoder_, decoder_, obs.begin()->second);  // the policy's single input
}

std::vector<float> CycloSplitInference::run_split(
  OnnxInference & encoder, OnnxInference & decoder, const std::vector<float> & x)
{
  std::copy(x.begin(), x.end(), encoder_obs_.at(encoder_input_).begin());
  const auto z = encoder.run(encoder_obs_);
  if (z.size() != kLatent) {
    throw std::runtime_error("Cyclo-BFM encoder returned a wrong latent size");
  }
  std::copy(z.begin(), z.end(), latent_.begin());
  std::copy(z.begin(), z.end(), decoder_obs_.at(latent_input_).begin());
  std::copy_n(x.begin(), kHistory, decoder_obs_.at(history_input_).begin());
  return decoder.run(decoder_obs_);
}

}  // namespace ai_sapiens_sim2real
