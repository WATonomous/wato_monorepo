// Copyright (c) 2025-present WATonomous. All rights reserved.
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

#include "map_anything/trt_engine.hpp"

#include <cuda_runtime.h>
#include <NvInfer.h>
#include <NvOnnxParser.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace wato::perception::map_anything
{

namespace
{

/// TensorRT keeps a reference to its logger in every runtime and builder, so there is one for the
/// process; the sink is the one passed to the latest loadOrBuild.
class Logger : public nvinfer1::ILogger
{
public:
  void setSink(LogFn sink)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sink_ = std::move(sink);
  }

  void log(Severity severity, const char * message) noexcept override
  {
    if (severity > Severity::kWARNING) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (sink_) {
      sink_(severity <= Severity::kERROR ? 0 : 1, std::string("TensorRT: ") + message);
    }
  }

private:
  std::mutex mutex_;
  LogFn sink_;
};

Logger & logger()
{
  static Logger instance;
  return instance;
}

nvinfer1::Dims toDims(const Shape & shape)
{
  nvinfer1::Dims dims{};
  dims.nbDims = static_cast<std::int32_t>(shape.size());
  for (std::size_t i = 0; i < shape.size(); ++i) {
    dims.d[i] = shape[i];
  }
  return dims;
}

std::string shapeText(const Shape & shape)
{
  std::ostringstream out;
  for (std::size_t i = 0; i < shape.size(); ++i) {
    out << (i ? "x" : "") << shape[i];
  }
  return out.str();
}

/// FNV-1a, for the cache key.
std::uint64_t fnv(const std::string & text, std::uint64_t hash = 1469598103934665603ULL)
{
  for (const unsigned char c : text) {
    hash = (hash ^ c) * 1099511628211ULL;
  }
  return hash;
}

std::string fileStamp(const std::filesystem::path & path)
{
  std::error_code ec;
  if (!std::filesystem::exists(path, ec)) {
    return "-";
  }
  const auto size = std::filesystem::file_size(path, ec);
  const auto time = std::filesystem::last_write_time(path, ec).time_since_epoch().count();
  return std::to_string(size) + ":" + std::to_string(time);
}

/// <graph>.<gpu>.sm<cc>.trt<version>.<hash>.engine
std::filesystem::path cachedPlanPath(
  const std::filesystem::path & onnx_path,
  const std::filesystem::path & cache_dir,
  const std::map<std::string, ShapeRange> & profile)
{
  int device = 0;
  cudaDeviceProp prop{};
  if (cudaGetDevice(&device) != cudaSuccess || cudaGetDeviceProperties(&prop, device) != cudaSuccess) {
    throw std::runtime_error("no CUDA device");
  }
  std::string gpu = prop.name;
  for (auto & c : gpu) {
    if (!std::isalnum(static_cast<unsigned char>(c))) {
      c = '_';
    }
  }
  std::string key = fileStamp(onnx_path) + "|" + fileStamp(onnx_path.string() + ".data");
  for (const auto & [name, range] : profile) {
    key += "|" + name + ":" + shapeText(range.min) + "," + shapeText(range.opt) + "," + shapeText(range.max);
  }
  char hash[17];
  std::snprintf(hash, sizeof(hash), "%016" PRIx64, fnv(key));
  const int version = getInferLibVersion();
  return cache_dir / (onnx_path.stem().string() + "." + gpu + ".sm" + std::to_string(prop.major) +
                      std::to_string(prop.minor) + ".trt" + std::to_string(version) + "." + hash + ".engine");
}

std::vector<char> buildPlan(
  const std::filesystem::path & onnx_path, const std::map<std::string, ShapeRange> & profile, Logger & log)
{
  std::unique_ptr<nvinfer1::IBuilder> builder(nvinfer1::createInferBuilder(log));
  if (!builder) {
    throw std::runtime_error("cannot create a TensorRT builder");
  }
  // TensorRT 11 networks are strongly typed: the graph's own casts and Q/DQ nodes set precisions.
  std::unique_ptr<nvinfer1::INetworkDefinition> network(builder->createNetworkV2(0));
  std::unique_ptr<nvonnxparser::IParser> parser(nvonnxparser::createParser(*network, log));
  if (!parser->parseFromFile(onnx_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING))) {
    std::string errors;
    for (int i = 0; i < parser->getNbErrors(); ++i) {
      errors += std::string("; ") + parser->getError(i)->desc();
    }
    throw std::runtime_error("cannot parse " + onnx_path.string() + errors);
  }
  std::unique_ptr<nvinfer1::IBuilderConfig> config(builder->createBuilderConfig());
  auto * optimization = builder->createOptimizationProfile();
  for (const auto & [name, range] : profile) {
    if (
      !optimization->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kMIN, toDims(range.min)) ||
      !optimization->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kOPT, toDims(range.opt)) ||
      !optimization->setDimensions(name.c_str(), nvinfer1::OptProfileSelector::kMAX, toDims(range.max)))
    {
      throw std::runtime_error("bad profile for input " + name);
    }
  }
  config->addOptimizationProfile(optimization);
  std::unique_ptr<nvinfer1::IHostMemory> plan(builder->buildSerializedNetwork(*network, *config));
  if (!plan) {
    throw std::runtime_error("TensorRT could not build " + onnx_path.string());
  }
  const auto * data = static_cast<const char *>(plan->data());
  return std::vector<char>(data, data + plan->size());
}

}  // namespace

std::int64_t elements(const Shape & shape)
{
  std::int64_t n = 1;
  for (const auto d : shape) {
    n *= d;
  }
  return n;
}

std::unique_ptr<TrtEngine> TrtEngine::loadOrBuild(
  const std::filesystem::path & onnx_path,
  const std::filesystem::path & cache_dir,
  const std::map<std::string, ShapeRange> & profile,
  const LogFn & log)
{
  auto & trt_log = logger();
  trt_log.setSink(log);
  std::unique_ptr<TrtEngine> self(new TrtEngine());
  self->plan_path_ = cachedPlanPath(onnx_path, cache_dir, profile);

  std::vector<char> plan;
  if (std::ifstream in{self->plan_path_, std::ios::binary}) {
    plan.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    if (log) {
      log(2, "loading cached engine " + self->plan_path_.string());
    }
  } else {
    if (!std::filesystem::exists(onnx_path)) {
      throw std::runtime_error("missing " + onnx_path.string() + " (export it with scripts/export_onnx.py)");
    }
    if (log) {
      log(2, "building the TensorRT engine for " + onnx_path.string() + " (a few minutes, once per GPU)");
    }
    const auto start = std::chrono::steady_clock::now();
    plan = buildPlan(onnx_path, profile, trt_log);
    std::filesystem::create_directories(cache_dir);
    const auto partial = self->plan_path_.string() + ".partial";
    {
      std::ofstream out(partial, std::ios::binary);
      out.write(plan.data(), static_cast<std::streamsize>(plan.size()));
      if (!out) {
        throw std::runtime_error("cannot write " + partial);
      }
    }
    std::filesystem::rename(partial, self->plan_path_);
    if (log) {
      const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      log(2, "built " + self->plan_path_.string() + " in " + std::to_string(static_cast<int>(seconds)) + " s");
    }
  }

  self->runtime_.reset(nvinfer1::createInferRuntime(trt_log));
  self->engine_.reset(self->runtime_->deserializeCudaEngine(plan.data(), plan.size()));
  if (!self->engine_) {
    throw std::runtime_error(
      "cannot deserialize " + self->plan_path_.string() + " (delete it to rebuild from " + onnx_path.string() + ")");
  }
  self->context_.reset(self->engine_->createExecutionContext());
  if (!self->context_) {
    throw std::runtime_error("cannot create an execution context for " + onnx_path.string());
  }
  for (int i = 0; i < self->engine_->getNbIOTensors(); ++i) {
    const char * name = self->engine_->getIOTensorName(i);
    if (self->engine_->getTensorDataType(name) != nvinfer1::DataType::kFLOAT) {
      throw std::runtime_error(onnx_path.string() + ": tensor " + name + " is not float32");
    }
    (self->engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT ? self->inputs_ : self->outputs_)
      .emplace_back(name);
  }
  return self;
}

TrtEngine::~TrtEngine()
{
  context_.reset();
  engine_.reset();
  runtime_.reset();
}

void TrtEngine::setInput(const std::string & name, const Shape & shape, const void * device)
{
  if (!context_->setInputShape(name.c_str(), toDims(shape))) {
    throw std::runtime_error("input " + name + " cannot take shape " + shapeText(shape));
  }
  if (!context_->setTensorAddress(name.c_str(), const_cast<void *>(device))) {
    throw std::runtime_error("cannot bind input " + name);
  }
}

void TrtEngine::setOutput(const std::string & name, void * device)
{
  if (!context_->setTensorAddress(name.c_str(), device)) {
    throw std::runtime_error("cannot bind output " + name);
  }
}

Shape TrtEngine::outputShape(const std::string & name) const
{
  const auto dims = context_->getTensorShape(name.c_str());
  return Shape(dims.d, dims.d + std::max(dims.nbDims, 0));
}

void TrtEngine::enqueue(void * stream)
{
  if (!context_->enqueueV3(static_cast<cudaStream_t>(stream))) {
    throw std::runtime_error("TensorRT enqueue failed for " + plan_path_.filename().string());
  }
}

}  // namespace wato::perception::map_anything
