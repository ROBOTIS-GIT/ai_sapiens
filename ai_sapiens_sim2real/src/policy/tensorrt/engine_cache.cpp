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

#include "engine_cache.hpp"

#include <fcntl.h>
#include <openssl/evp.h>
#include <sys/file.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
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

onnx::ModelProto parse_model(const std::vector<char> & bytes)
{
  onnx::ModelProto model;
  if (!model.ParseFromArray(bytes.data(), static_cast<int>(bytes.size()))) {
    throw std::runtime_error("Cannot read ONNX model");
  }
  return model;
}

// Calls back for the message and every message nested in it, including subgraphs,
// functions and sparse tensors.
void visit(
  const google::protobuf::Message & message,
  const std::function<void(const google::protobuf::Message &)> & callback)
{
  callback(message);
  const auto * reflection = message.GetReflection();
  std::vector<const google::protobuf::FieldDescriptor *> fields;
  reflection->ListFields(message, &fields);
  for (const auto * field : fields) {
    if (field->cpp_type() != google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE) {
      continue;
    }
    if (field->is_repeated()) {
      for (int i = 0; i < reflection->FieldSize(message, field); ++i) {
        visit(reflection->GetRepeatedMessage(message, field, i), callback);
      }
    } else {
      visit(reflection->GetMessage(message, field), callback);
    }
  }
}

bool is_gather(const onnx::NodeProto & node)
{
  return node.op_type() == "Gather" || node.op_type() == "GatherElements" ||
         node.op_type() == "GatherND";
}

void require_constant_gather_indices(const onnx::GraphProto & graph)
{
  std::set<std::string> constants;
  for (const auto & tensor : graph.initializer()) {
    constants.insert(tensor.name());
  }
  for (const auto & node : graph.node()) {
    if (node.op_type() == "Constant") {
      constants.insert(node.output().begin(), node.output().end());
    }
    if (is_gather(node) && node.input_size() >= 2 && !constants.count(node.input(1))) {
      throw std::runtime_error("runtime Gather indices require CPU bounds checking");
    }
  }
}

// Files holding external initializers, relative to the model directory.
std::set<std::string> external_data_files(const onnx::ModelProto & model)
{
  std::set<std::string> files;
  visit(model, [&files](const google::protobuf::Message & message) {
      if (const auto * tensor = dynamic_cast<const onnx::TensorProto *>(&message)) {
        for (const auto & item : tensor->external_data()) {
          if (item.key() == "location") {
            files.insert(item.value());
          }
        }
      }
    });
  return files;
}

std::string cache_key(
  const fs::path & model, const std::vector<char> & bytes, const std::string & target)
{
  std::string key = target + ":" + digest(bytes.data(), bytes.size());
  for (const auto & file : external_data_files(parse_model(bytes))) {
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

// Plans are named <model>-<key>.plan, so a rebuilt model can drop the plans it replaced.
// Each model has one <model>.lock that is never deleted: removing a lock file that another
// process holds would let a third process lock a new file at the same path.
std::string model_tag(const fs::path & model)
{
  const auto path = fs::weakly_canonical(fs::absolute(model)).string();
  return digest(path.data(), path.size()).substr(0, 16);
}

bool ends_with(const std::string & text, const std::string & suffix)
{
  return text.size() >= suffix.size() &&
         text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// Call with the model lock held.
void remove_stale_plans(const fs::path & current, const std::string & tag)
{
  std::error_code error;
  for (const auto & entry : fs::directory_iterator(current.parent_path(), error)) {
    const auto name = entry.path().filename().string();
    if (name.rfind(tag + "-", 0) == 0 && ends_with(name, ".plan") && entry.path() != current) {
      fs::remove(entry.path(), error);
    }
  }
}

// Returns nullptr when the plan is missing or was built by an incompatible TensorRT.
std::unique_ptr<nvinfer1::ICudaEngine> load_cached_plan(
  const fs::path & path, nvinfer1::IRuntime & runtime)
{
  if (!fs::exists(path)) {
    return nullptr;
  }
  const auto plan = read_file(path);
  return std::unique_ptr<nvinfer1::ICudaEngine>(
    plan.empty() ? nullptr : runtime.deserializeCudaEngine(plan.data(), plan.size()));
}

// A cache that cannot be written only costs the next start a rebuild.
void save_plan(const fs::path & path, const nvinfer1::IHostMemory & plan, const std::string & tag)
{
  const auto temporary = path.string() + ".tmp";
  try {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.write(static_cast<const char *>(plan.data()), plan.size());
    out.close();
    fs::rename(temporary, path);
  } catch (const std::exception & error) {
    std::error_code ignored;
    fs::remove(temporary, ignored);
    std::cerr << "[TensorRT] Cannot cache engine " << path << ": " << error.what()
              << "; it will be rebuilt on the next start" << std::endl;
    return;
  }
  remove_stale_plans(path, tag);
}
}  // namespace

void require_tensorrt_support(const std::string & model)
{
  // TensorRT can return zero for out-of-bounds Gather indices. ONNX Runtime reports an
  // inference error, which the controller counts against its fault budget.
  visit(parse_model(read_file(model)), [](const google::protobuf::Message & message) {
      if (const auto * graph = dynamic_cast<const onnx::GraphProto *>(&message)) {
        require_constant_gather_indices(*graph);
      }
    });
}

std::unique_ptr<nvinfer1::ICudaEngine> load_engine(
  const std::string & model, const std::string & target, nvinfer1::IRuntime & runtime,
  const BuildPlan & build)
{
  const auto model_bytes = read_file(model);
  const auto key = cache_key(model, model_bytes, target);
  const auto tag = model_tag(model);
  const auto directory = cache_directory();
  const auto path = directory / (tag + "-" + key + ".plan");
  CacheLock lock((directory / (tag + ".lock")).string());
  if (auto cached = load_cached_plan(path, runtime)) {
    std::cout << "[TensorRT] Loaded cached engine " << path << std::endl;
    return cached;
  }

  std::cout << "[TensorRT] Building engine for " << model
            << " (new or changed model; this takes a few seconds)" << std::endl;
  const auto started = std::chrono::steady_clock::now();
  auto plan = build();
  std::unique_ptr<nvinfer1::ICudaEngine> engine(
    runtime.deserializeCudaEngine(plan->data(), plan->size()));
  if (!engine) {
    throw std::runtime_error("Cannot deserialize newly built TensorRT engine");
  }
  if (cache_key(model, read_file(model), target) != key) {
    throw std::runtime_error("ONNX policy changed during engine construction");
  }
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;
  std::cout << "[TensorRT] Built engine for " << model << " in " << elapsed.count() << " s"
            << std::endl;
  save_plan(path, *plan, tag);
  return engine;
}

}  // namespace ai_sapiens_sim2real
