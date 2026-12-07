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

#include <cuda_runtime_api.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/policy/gpu_inference.hpp"
#include "engine_cache.hpp"
#include "onnxruntime_cxx_api.h"  // NOLINT(build/include_subdir)
#include "NvOnnxParser.h"  // NOLINT(build/include_subdir)

namespace ai_sapiens_sim2real
{
namespace
{
using namespace nvinfer1;  // NOLINT(build/namespaces)

void require(bool ok, const std::string & what)
{
  if (!ok) {
    throw std::runtime_error("TensorRT: " + what);
  }
}

void check(cudaError_t status)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(cudaGetErrorString(status));
  }
}

class Logger : public ILogger
{
  void log(Severity severity, const char * message) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::cerr << "[TensorRT] " << message << std::endl;
    }
  }
};

// TensorRT shares its logger across all policy runtimes in the process.
Logger & logger()
{
  static Logger instance;
  return instance;
}

Dims dimensions(const std::vector<int64_t> & shape)
{
  Dims dims{};
  require(shape.size() <= Dims::MAX_DIMS, "unsupported tensor rank");
  dims.nbDims = static_cast<int>(shape.size());
  for (size_t i = 0; i < shape.size(); ++i) {
    require(shape[i] > 0 && shape[i] <= std::numeric_limits<int32_t>::max(), "invalid dimension");
    dims.d[i] = static_cast<int32_t>(shape[i]);
  }
  return dims;
}

// Bump when a builder setting outside policy_engine_target() changes the policy engine.
constexpr char kPolicyBuildRevision[] = "fp32-batch1-v2";
constexpr size_t kPolicyWorkspaceBytes = 256ULL << 20;

// Builder objects for one explicit-batch network. TensorRT 10+ builds FP32 by default.
struct NetworkBuild
{
  explicit NetworkBuild(size_t workspace_bytes)
  : builder(createInferBuilder(logger()))
  {
    require(builder != nullptr, "cannot create builder");
    network.reset(builder->createNetworkV2(0));
    require(network != nullptr, "cannot create network");
    config.reset(builder->createBuilderConfig());
    require(config != nullptr, "cannot create builder configuration");
    config->setMemoryPoolLimit(MemoryPoolType::kWORKSPACE, workspace_bytes);
  }

  std::unique_ptr<IHostMemory> serialize(const std::string & what)
  {
    std::unique_ptr<IHostMemory> plan(builder->buildSerializedNetwork(*network, *config));
    require(plan != nullptr, what + " build failed");
    return plan;
  }

  std::unique_ptr<IBuilder> builder;
  std::unique_ptr<INetworkDefinition> network;
  std::unique_ptr<IBuilderConfig> config;
};

// Everything besides the model that changes a built policy engine: builder settings,
// library versions and the GPU. The engine cache key includes it.
std::string policy_engine_target()
{
  int device, driver, runtime;
  cudaDeviceProp props{};
  check(cudaGetDevice(&device));
  check(cudaGetDeviceProperties(&props, device));
  check(cudaDriverGetVersion(&driver));
  check(cudaRuntimeGetVersion(&runtime));
  std::ostringstream target;
  target << kPolicyBuildRevision << ":workspace=" << kPolicyWorkspaceBytes
         << ":tensorrt=" << getInferLibVersion() << ":driver=" << driver << ":cuda=" << runtime
         << ":onnxruntime=" << OrtGetApiBase()->GetVersionString() << ":gpu=" << props.name << ":";
  target.write(props.uuid.bytes, sizeof(props.uuid.bytes));
  return target.str();
}

// Basic ONNX Runtime folding resolves Slice axes exported through Unsqueeze into constants
// without introducing ORT-only operators, which keeps the parsed graph simple for TensorRT.
class FoldedModel
{
public:
  FoldedModel()
  {
    auto pattern = (std::filesystem::temp_directory_path() / "ai-sapiens-onnx-XXXXXX").string();
    require(mkdtemp(pattern.data()) != nullptr, "cannot create model staging directory");
    directory_ = pattern;
  }
  ~FoldedModel()
  {
    std::error_code error;
    std::filesystem::remove_all(directory_, error);
  }
  FoldedModel(const FoldedModel &) = delete;
  FoldedModel & operator=(const FoldedModel &) = delete;

  std::vector<char> fold(const std::string & model) const
  {
    const auto path = (directory_ / "policy.onnx").string();
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "tensorrt_export");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetGraphOptimizationLevel(ORT_ENABLE_BASIC);
    options.SetOptimizedModelFilePath(path.c_str());
    Ort::Session fold(env, model.c_str(), options);
    std::ifstream folded(path, std::ios::ate | std::ios::binary);
    folded.exceptions(std::ios::badbit | std::ios::failbit);
    std::vector<char> bytes(static_cast<size_t>(folded.tellg()));
    folded.seekg(0);
    folded.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    return bytes;
  }

private:
  std::filesystem::path directory_;
};

// The parser owns the parsed weights, so it must outlive the engine build.
std::unique_ptr<nvonnxparser::IParser> parse_policy(
  INetworkDefinition & network, const std::string & model)
{
  std::unique_ptr<nvonnxparser::IParser> parser(nvonnxparser::createParser(network, logger()));
  require(parser != nullptr, "cannot create ONNX parser");
  const auto folded = FoldedModel().fold(model);
  // Folding preserves references to the original model's external weight files.
  const auto original = std::filesystem::absolute(model).string();
  if (!parser->parse(folded.data(), folded.size(), original.c_str())) {
    const auto * reason = parser->getNbErrors() ? parser->getError(0) : nullptr;
    throw std::runtime_error("TensorRT cannot parse " + model + ": " +
            (reason ? reason->desc() : "unknown parser error"));
  }
  return parser;
}

// Policies run one observation at a time, so a dynamic batch dimension is fixed to one.
void fix_dynamic_batch(
  NetworkBuild & build, const std::vector<std::string> & names,
  const std::vector<std::vector<int64_t>> & shapes)
{
  auto * profile = build.builder->createOptimizationProfile();  // Owned by the builder.
  require(profile != nullptr, "cannot create profile");
  bool dynamic = false;
  for (int i = 0; i < build.network->getNbInputs(); ++i) {
    const auto * input = build.network->getInput(i);
    const auto dims = input->getDimensions();
    if (std::find(dims.d, dims.d + dims.nbDims, -1) == dims.d + dims.nbDims) {
      continue;
    }
    dynamic = true;
    const auto name = std::find(names.begin(), names.end(), input->getName());
    require(name != names.end(), "unknown ONNX input");
    const auto fixed = dimensions(shapes.at(name - names.begin()));
    for (auto selector : {OptProfileSelector::kMIN, OptProfileSelector::kOPT,
        OptProfileSelector::kMAX})
    {
      require(profile->setDimensions(input->getName(), selector, fixed), "invalid batch profile");
    }
  }
  if (dynamic) {
    require(build.config->addOptimizationProfile(profile) >= 0, "cannot add batch profile");
  }
}

std::unique_ptr<IHostMemory> build_policy_engine(
  const std::string & model, const std::vector<std::string> & names,
  const std::vector<std::vector<int64_t>> & shapes)
{
  NetworkBuild build(kPolicyWorkspaceBytes);
  const auto parser = parse_policy(*build.network, model);
  fix_dynamic_batch(build, names, shapes);
  return build.serialize("FP32 policy engine");
}

struct Buffer
{
  std::unique_ptr<void, decltype(&cudaFree)> device{nullptr, cudaFree};
  std::unique_ptr<void, decltype(&cudaFreeHost)> host{nullptr, cudaFreeHost};
  size_t bytes;
  explicit Buffer(size_t size)
  : bytes(size)
  {
    void * ptr = nullptr;
    check(cudaMalloc(&ptr, bytes));
    device.reset(ptr);
    check(cudaMallocHost(&ptr, bytes));
    host.reset(ptr);
    std::memset(host.get(), 0, bytes);
  }
};

constexpr int32_t kWakeElements = 16;
constexpr size_t kWakeWorkspaceBytes = 1ULL << 20;

std::unique_ptr<ICudaEngine> build_wake_engine(IRuntime & runtime)
{
  NetworkBuild build(kWakeWorkspaceBytes);
  auto * input = build.network->addInput("wake_in", DataType::kFLOAT, Dims2{1, kWakeElements});
  require(input != nullptr, "cannot add wake-up input");
  auto * relu = build.network->addActivation(*input, ActivationType::kRELU);
  require(relu != nullptr, "cannot add wake-up layer");
  relu->getOutput(0)->setName("wake_out");
  build.network->markOutput(*relu->getOutput(0));
  const auto plan = build.serialize("wake-up engine");
  std::unique_ptr<ICudaEngine> engine(runtime.deserializeCudaEngine(plan->data(), plan->size()));
  require(engine != nullptr, "cannot load wake-up engine");
  return engine;
}

// Jetson power-gates the idle GPU engine between 50 Hz policy steps, so the first launch
// after the gap pays roughly 0.4 ms to ungate it. One process-wide worker runs a tiny
// engine on request, one control period ahead, so policy inference starts on an awake GPU.
class GpuWaker
{
public:
  explicit GpuWaker(int priority)
  : priority_(priority)
  {
    require(sem_init(&request_, 0, 0) == 0, "cannot create wake-up semaphore");
    runtime_.reset(createInferRuntime(logger()));
    require(runtime_ != nullptr, "cannot create wake-up runtime");
    engine_ = build_wake_engine(*runtime_);
    context_.reset(engine_->createExecutionContext());
    require(context_ != nullptr, "cannot create wake-up context");
    buffers_.reserve(engine_->getNbIOTensors());
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      buffers_.emplace_back(kWakeElements * sizeof(float));
      require(context_->setTensorAddress(engine_->getIOTensorName(i),
        buffers_.back().device.get()), "cannot bind wake-up tensor");
    }
    cudaStream_t stream;
    check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
    stream_.reset(stream);
    wake();  // Load the kernel before control starts.
    worker_ = std::thread(&GpuWaker::loop, this);
  }

  ~GpuWaker()
  {
    running_ = false;
    sem_post(&request_);
    worker_.join();
    sem_destroy(&request_);
  }

  GpuWaker(const GpuWaker &) = delete;
  GpuWaker & operator=(const GpuWaker &) = delete;

  // Called from the realtime thread. Never blocks; repeated requests collapse into one.
  void request()
  {
    if (!pending_.exchange(true)) {
      sem_post(&request_);
    }
  }

private:
  void loop()
  {
    sched_param param{};
    param.sched_priority = priority_;
    if (priority_ > 0 && pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
      std::cerr << "[TensorRT] GPU wake-up worker cannot use FIFO priority " << priority_
                << "; it runs with normal priority" << std::endl;
    }
    while (true) {
      if (sem_wait(&request_) != 0) {
        if (errno == EINTR) {
          continue;
        }
        break;
      }
      if (!running_) {
        break;
      }
      try {
        wake();
      } catch (const std::exception & error) {
        // Inference still works without the wake-up; it only pays the ungate latency.
        std::cerr << "[TensorRT] GPU wake-up stopped: " << error.what() << std::endl;
        break;
      }
      pending_ = false;
    }
  }

  void wake()
  {
    require(context_->enqueueV3(stream_.get()), "wake-up enqueue failed");
    check(cudaStreamSynchronize(stream_.get()));
  }

  int priority_;
  sem_t request_;
  std::atomic<bool> pending_{false};
  std::atomic<bool> running_{true};
  std::unique_ptr<IRuntime> runtime_;
  std::unique_ptr<ICudaEngine> engine_;
  std::unique_ptr<IExecutionContext> context_;
  std::vector<Buffer> buffers_;
  std::unique_ptr<std::remove_pointer_t<cudaStream_t>, decltype(&cudaStreamDestroy)>
  stream_{nullptr, cudaStreamDestroy};
  std::thread worker_;
};

// The CUDA context is process-wide, so one waker serves every policy. It lives while any
// TensorRT policy does, which keeps its teardown out of library unload. Policies in one
// process share the node's priority, so the first one sets it.
std::shared_ptr<GpuWaker> shared_waker(int priority)
{
  static std::mutex mutex;
  static std::weak_ptr<GpuWaker> instance;
  std::lock_guard<std::mutex> lock(mutex);
  auto waker = instance.lock();
  if (!waker) {
    waker = std::make_shared<GpuWaker>(priority);
    instance = waker;
  }
  return waker;
}

class TensorRtInference : public GpuInference
{
public:
  TensorRtInference(
    const std::string & path, const std::vector<std::string> & names,
    const std::vector<std::vector<int64_t>> & shapes, const std::string & output,
    const std::vector<int64_t> & output_shape, const GpuWakeOptions & wake)
  : names_(names)
  {
    require_tensorrt_support(path);
    runtime_.reset(createInferRuntime(logger()));
    require(runtime_ != nullptr, "cannot create runtime");
    engine_ = load_engine(path, policy_engine_target(), *runtime_, [&]() {
          return build_policy_engine(path, names, shapes);
      });
    context_.reset(engine_->createExecutionContext());
    require(context_ != nullptr, "cannot create execution context");
    require(engine_->getNbIOTensors() == static_cast<int>(names.size() + 1), "I/O count mismatch");
    for (size_t i = 0; i < names.size(); ++i) {
      require(engine_->getTensorIOMode(names[i].c_str()) == TensorIOMode::kINPUT, "missing input");
      require(context_->setInputShape(names[i].c_str(), dimensions(shapes[i])), "input shape");
      inputs_.push_back(bind(names[i], shapes[i]));
    }
    require(engine_->getTensorIOMode(output.c_str()) == TensorIOMode::kOUTPUT, "missing output");
    output_ = std::make_unique<Buffer>(bind(output, output_shape));
    cudaStream_t stream;
    check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
    stream_.reset(stream);
    execute();  // All allocation, compilation and first execution precede policy activation.
    if (wake.enabled) {
      try {
        waker_ = shared_waker(wake.priority);
      } catch (const std::exception & error) {
        std::cerr << "[TensorRT] GPU wake-up unavailable: " << error.what() << std::endl;
      }
    }
  }

  void run(
    const std::unordered_map<std::string, std::vector<float>> & inputs,
    std::vector<float> & output) override
  {
    for (size_t i = 0; i < names_.size(); ++i) {
      std::memcpy(inputs_[i].host.get(), inputs.at(names_[i]).data(), inputs_[i].bytes);
    }
    execute();
    std::memcpy(output.data(), output_->host.get(), output_->bytes);
  }

  void prepare() override
  {
    if (waker_) {
      waker_->request();
    }
  }

private:
  Buffer bind(const std::string & name, const std::vector<int64_t> & shape)
  {
    const auto * key = name.c_str();
    const auto dims = context_->getTensorShape(key);
    require(dims.nbDims == static_cast<int>(shape.size()) &&
      std::equal(shape.begin(), shape.end(), dims.d), "unexpected shape: " + name);
    require(engine_->getTensorDataType(key) == DataType::kFLOAT &&
      engine_->getTensorFormat(key) == TensorFormat::kLINEAR &&
      engine_->getTensorLocation(key) == TensorLocation::kDEVICE, "unsupported I/O: " + name);
    // Shapes and element counts were validated against the ONNX model by the caller.
    Buffer buffer(std::accumulate(shape.begin(), shape.end(), sizeof(float), std::multiplies<>()));
    require(context_->setTensorAddress(key, buffer.device.get()), "cannot bind: " + name);
    return buffer;
  }

  void execute()
  {
    for (auto & input : inputs_) {
      check(cudaMemcpyAsync(input.device.get(), input.host.get(), input.bytes,
          cudaMemcpyHostToDevice, stream_.get()));
    }
    require(context_->enqueueV3(stream_.get()), "enqueue failed");
    check(cudaMemcpyAsync(output_->host.get(), output_->device.get(), output_->bytes,
        cudaMemcpyDeviceToHost, stream_.get()));
    check(cudaStreamSynchronize(stream_.get()));
  }

  std::vector<std::string> names_;
  std::unique_ptr<IRuntime> runtime_;
  std::unique_ptr<ICudaEngine> engine_;
  std::unique_ptr<IExecutionContext> context_;
  std::vector<Buffer> inputs_;
  std::unique_ptr<Buffer> output_;
  std::unique_ptr<std::remove_pointer_t<cudaStream_t>, decltype(&cudaStreamDestroy)>
  stream_{nullptr, cudaStreamDestroy};
  std::shared_ptr<GpuWaker> waker_;
};
}  // namespace

extern "C" GpuInference * create_gpu_inference(
  const std::string & path, const std::vector<std::string> & names,
  const std::vector<std::vector<int64_t>> & shapes, const std::string & output,
  const std::vector<int64_t> & output_shape, const GpuWakeOptions & wake)
{
  return new TensorRtInference(path, names, shapes, output, output_shape, wake);
}

}  // namespace ai_sapiens_sim2real
