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
#include "engine_cache.hpp"

#include <fcntl.h>
#include <openssl/evp.h>
#include <sys/file.h>
#include <unistd.h>

#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "onnx/onnx_pb.h"

namespace ai_sapiens_sim2real
{
namespace
{
namespace fs = std::filesystem;

std::vector<char> read_file(const fs::path & path)
{
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  in.exceptions(std::ios::badbit | std::ios::failbit);
  std::vector<char> bytes(static_cast<size_t>(in.tellg()));
  in.seekg(0);
  in.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  return bytes;
}

std::string digest(const void * data, size_t size)
{
  std::array<unsigned char, EVP_MAX_MD_SIZE> bytes{};
  unsigned int length = 0;
  if (!EVP_Digest(data, size, bytes.data(), &length, EVP_sha256(), nullptr)) {
    throw std::runtime_error("SHA-256 failed");
  }
  std::ostringstream result;
  for (unsigned int i = 0; i < length; ++i) {
    result << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(bytes[i]);
  }
  return result.str();
}

// TensorRT can return zero for out-of-bounds Gather indices. ORT reports
// an inference error, which the controller counts against its fault budget.
void check_gather_indices(const onnx::GraphProto & graph)
{
  std::set<std::string> constants;
  for (const auto & tensor : graph.initializer()) {
    constants.insert(tensor.name());
  }
  for (const auto & node : graph.node()) {
    if (node.op_type() == "Constant") {
      constants.insert(node.output().begin(), node.output().end());
    }
    if ((node.op_type() == "Gather" || node.op_type() == "GatherElements" ||
      node.op_type() == "GatherND") && node.input_size() >= 2 && !constants.count(node.input(1)))
    {
      throw std::runtime_error("runtime Gather indices require CPU bounds checking");
    }
  }
}

// External initializers may also occur in nested graphs, functions and sparse tensors.
void inspect_model(
  const google::protobuf::Message & message, std::set<std::string> & files)
{
  if (message.GetDescriptor() == onnx::GraphProto::descriptor()) {
    check_gather_indices(static_cast<const onnx::GraphProto &>(message));
  }
  if (message.GetDescriptor() == onnx::TensorProto::descriptor()) {
    const auto & tensor = static_cast<const onnx::TensorProto &>(message);
    for (const auto & item : tensor.external_data()) {
      if (item.key() == "location") {
        files.insert(item.value());
      }
    }
    return;
  }
  const auto * reflection = message.GetReflection();
  std::vector<const google::protobuf::FieldDescriptor *> fields;
  reflection->ListFields(message, &fields);
  for (const auto * field : fields) {
    if (field->cpp_type() != google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE) {
      continue;
    }
    if (field->is_repeated()) {
      for (int i = 0; i < reflection->FieldSize(message, field); ++i) {
        inspect_model(reflection->GetRepeatedMessage(message, field, i), files);
      }
    } else {
      inspect_model(reflection->GetMessage(message, field), files);
    }
  }
}

std::string cache_key(
  const fs::path & model, const std::vector<char> & bytes, const std::string & target)
{
  onnx::ModelProto proto;
  if (!proto.ParseFromArray(bytes.data(), bytes.size())) {
    throw std::runtime_error("Cannot read ONNX model for TensorRT cache");
  }
  std::set<std::string> files;
  inspect_model(proto, files);
  std::string key = target + ":" + digest(bytes.data(), bytes.size());
  for (const auto & file : files) {
    const auto data = read_file(model.parent_path() / file);
    key += digest(data.data(), data.size());
  }
  return digest(key.data(), key.size());
}

fs::path cache_directory()
{
  const char * base = std::getenv("XDG_CACHE_HOME");
  fs::path dir;
  if (base && *base) {
    dir = base;
  } else {
    const char * home = std::getenv("HOME");
    if (!home || !*home) {
      throw std::runtime_error("No TensorRT cache directory (set XDG_CACHE_HOME)");
    }
    dir = fs::path(home) / ".cache";
  }
  dir /= "ai_sapiens_sim2real/tensorrt";
  fs::create_directories(dir);
  return dir;
}

class CacheLock
{
public:
  explicit CacheLock(const std::string & path)
  : fd_(open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600))
  {
    if (fd_ < 0) {
      throw std::runtime_error("Cannot open TensorRT cache lock: " + path);
    }
    if (flock(fd_, LOCK_EX) != 0) {
      close(fd_);
      throw std::runtime_error("Cannot lock TensorRT cache: " + path);
    }
  }
  ~CacheLock() {close(fd_);}
  CacheLock(const CacheLock &) = delete;
  CacheLock & operator=(const CacheLock &) = delete;

private:
  int fd_;
};
}  // namespace

std::unique_ptr<nvinfer1::ICudaEngine> load_engine(
  const std::string & model, const std::string & target, nvinfer1::IRuntime & runtime,
  const BuildPlan & build)
{
  const auto model_bytes = read_file(model);
  const auto key = cache_key(model, model_bytes, target);
  const auto path = cache_directory() / (key + ".plan");
  CacheLock lock(path.string() + ".lock");
  if (std::filesystem::exists(path)) {
    const auto plan = read_file(path);
    if (!plan.empty()) {
      std::unique_ptr<nvinfer1::ICudaEngine> engine(
        runtime.deserializeCudaEngine(plan.data(), plan.size()));
      if (engine) {
        std::cout << "[TensorRT] Loaded cached engine " << path << std::endl;
        return engine;
      }
    }
  }

  auto plan = build();
  std::unique_ptr<nvinfer1::ICudaEngine> engine(
    runtime.deserializeCudaEngine(plan->data(), plan->size()));
  if (!engine) {
    throw std::runtime_error("Cannot deserialize newly built TensorRT engine");
  }
  if (cache_key(model, read_file(model), target) != key) {
    throw std::runtime_error("ONNX policy changed during engine construction");
  }
  const auto temporary = path.string() + ".tmp";
  std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.write(static_cast<const char *>(plan->data()), plan->size());
  out.close();
  std::filesystem::rename(temporary, path);
  std::cout << "[TensorRT] Built and cached engine " << path << std::endl;
  return engine;
}

}  // namespace ai_sapiens_sim2real
