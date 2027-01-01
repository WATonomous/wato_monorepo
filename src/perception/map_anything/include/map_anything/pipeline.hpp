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

#include <cstddef>
#include <cstdint>
#include <Eigen/Core>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "map_anything/image_decoder.hpp"
#include "map_anything/rig_fit.hpp"
#include "map_anything/trt_engine.hpp"

namespace wato::perception::map_anything
{

/// What scripts/export_onnx.py wrote to export.json next to the graphs.
struct ModelInfo
{
  std::string checkpoint;
  std::string precision;
  int width = 0;  ///< model input, pixels (a multiple of 14)
  int height = 0;
  int channels = 0;  ///< encoder feature channels
  int max_views = 0;  ///< largest number of images in one request
};

/// Reads export.json. Throws std::runtime_error.
ModelInfo readModelInfo(const std::filesystem::path & path);

struct PipelineConfig
{
  std::filesystem::path model_dir;  ///< rays.onnx, encoder.onnx, core.onnx, export.json
  std::filesystem::path engine_cache_dir;  ///< built TensorRT engines
  int crop_bottom = 0;  ///< rows at the bottom of every image to leave out (the car's roof rack)
  int encoder_cache_views = 32;  ///< encoded images kept on the GPU for later requests
  int frame_buffer_size = 30;  ///< live frames kept per camera (addFrame), 0 = none
  double stamp_tolerance = 1e-3;  ///< s, how far a cached or live image's stamp may be from the asked one
};

/// A camera frame in GPU memory, as a NITROS subscriber hands it over: interleaved RGB (or BGR)
/// uint8.
struct GpuFrame
{
  const std::uint8_t * rgb = nullptr;
  std::size_t pitch = 0;  ///< bytes per row
  int width = 0;
  int height = 0;
  bool bgr = false;
};

/// Thrown by predict() when images were sent without data and the pipeline has neither encoded
/// nor live copies of them; the caller sends them again with the data.
class MissingImages : public std::invalid_argument
{
public:
  explicit MissingImages(std::vector<std::size_t> views)
  : std::invalid_argument(std::to_string(views.size()) + " images sent without data are not available")
  , views_(std::move(views))
  {}

  /// Indices into predict()'s views.
  const std::vector<std::size_t> & views() const
  {
    return views_;
  }

private:
  std::vector<std::size_t> views_;
};

/// One image of a request.
struct ViewInput
{
  std::string camera;  ///< camera (optical frame) name
  std::int64_t stamp_ns = 0;  ///< with camera, identifies the image for the cache and the live frames
  /// The image; without data (size 0) the encoded or live copy of camera's image at stamp_ns.
  EncodedImage image;
  Eigen::Matrix3d intrinsics = Eigen::Matrix3d::Identity();  ///< of the full (rectified) image
  /// Optional lidar points in the camera's optical frame at the image's time: point_count float32
  /// x, y, z triples, point_stride bytes apart.
  const std::uint8_t * points = nullptr;
  std::size_t point_count = 0;
  std::size_t point_stride = 0;
};

struct Timing
{
  double preprocess_ms = 0.0;  ///< decode, crop / resize, rays, depth (GPU time)
  double encoder_ms = 0.0;
  double core_ms = 0.0;
  double total_ms = 0.0;  ///< wall time of predict()
  std::size_t encoded = 0;  ///< images that went through the encoder (the rest came from the cache)
  std::size_t live = 0;  ///< of those, images taken from the live frames
};

struct Prediction
{
  Poses world_from_cameras;  ///< one per view, in the first view's camera frame, metric
  Timing timing;
};

/// MapAnything pose inference on TensorRT: images (and optional lidar points) of any number of
/// cameras -> every camera's pose in the first camera's frame, metric.
///
/// Per request: decode on the GPU (nvJPEG), crop to the box centred on the principal point and
/// resize (CUDA), encode the images not seen before (DINOv2 engine; encoded images are cached, so
/// the frame set shared by consecutive requests is encoded once), add each camera's ray encoding
/// (computed once per camera) and the lidar depth, and run the multi-view transformer and pose
/// heads (core engine).
///
/// Live frames: addFrame() preprocesses camera frames already on the GPU (NITROS) as they arrive
/// and keeps the last frame_buffer_size per camera, so a request can name them by camera and stamp
/// instead of sending them. One predict() at a time; addFrame() may run concurrently with it.
class Pipeline
{
public:
  /// Loads (or builds, the first time on a GPU) the engines. Throws std::runtime_error.
  Pipeline(const PipelineConfig & config, const LogFn & log);
  ~Pipeline();
  Pipeline(const Pipeline &) = delete;
  Pipeline & operator=(const Pipeline &) = delete;

  const ModelInfo & model() const;

  /// Throws MissingImages for images sent without data that are not available,
  /// std::invalid_argument for a request that cannot be served (view count, an image the crop box
  /// does not fit) and std::runtime_error for a failure.
  Prediction predict(const std::vector<ViewInput> & views);

  /// Preprocesses a live frame into the frame buffer, asynchronously on frameStream(). The caller
  /// makes frameStream() wait for the frame's producer first (a NITROS read handle on it) and may
  /// release the frame once this returns: the read is ordered on frameStream().
  void addFrame(
    const std::string & camera, std::int64_t stamp_ns, const Eigen::Matrix3d & intrinsics, const GpuFrame & frame);

  /// cudaStream_t of the live-frame preprocessing.
  void * frameStream() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wato::perception::map_anything
