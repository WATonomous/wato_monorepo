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

#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace nvinfer1
{
class ICudaEngine;
class IExecutionContext;
class IRuntime;
}  // namespace nvinfer1

namespace wato::perception::map_anything
{

/// Log sink for TensorRT and the pipeline: severity 0 error, 1 warning, 2 info. TensorRT may call
/// it from any thread for the life of the process, so it must not capture short-lived objects.
using LogFn = std::function<void(int severity, const std::string & message)>;

using Shape = std::vector<std::int64_t>;

/// min / opt / max shape of one dynamic input.
struct ShapeRange
{
  Shape min;
  Shape opt;
  Shape max;
};

/// A TensorRT engine with one optimization profile, all inputs and outputs float32 device tensors.
///
/// Engines are specific to the GPU and the TensorRT version, so they are built from the ONNX graph
/// on the machine that runs them and cached: the cache file name holds the GPU, its compute
/// capability, the TensorRT version and a hash of the graph files and the profile.
class TrtEngine
{
public:
  /// Loads the cached engine for onnx_path, or builds it (minutes for the large graphs) and caches
  /// it in cache_dir. Throws std::runtime_error on failure.
  static std::unique_ptr<TrtEngine> loadOrBuild(
    const std::filesystem::path & onnx_path,
    const std::filesystem::path & cache_dir,
    const std::map<std::string, ShapeRange> & profile,
    const LogFn & log);

  ~TrtEngine();
  TrtEngine(const TrtEngine &) = delete;
  TrtEngine & operator=(const TrtEngine &) = delete;

  /// Sets an input's shape and device address. Throws on a shape outside the profile.
  void setInput(const std::string & name, const Shape & shape, const void * device);
  /// Sets an output's device address.
  void setOutput(const std::string & name, void * device);
  /// Output shape for the input shapes set so far.
  Shape outputShape(const std::string & name) const;
  /// Enqueues the engine on stream. Throws on failure.
  void enqueue(void * stream);

  const std::vector<std::string> & inputs() const
  {
    return inputs_;
  }

  const std::vector<std::string> & outputs() const
  {
    return outputs_;
  }

  const std::filesystem::path & planPath() const
  {
    return plan_path_;
  }

private:
  TrtEngine() = default;

  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  std::vector<std::string> inputs_;
  std::vector<std::string> outputs_;
  std::filesystem::path plan_path_;
};

/// Number of elements of a shape.
std::int64_t elements(const Shape & shape);

}  // namespace wato::perception::map_anything
