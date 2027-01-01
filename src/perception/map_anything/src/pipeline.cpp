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

#include "map_anything/pipeline.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <Eigen/Geometry>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "map_anything/preprocess.hpp"

#include <yaml-cpp/yaml.h>

namespace wato::perception::map_anything
{

namespace
{

constexpr int kPatch = 14;

void check(cudaError_t status, const char * what)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(status));
  }
}

/// Device array of T that frees itself.
template <typename T>
class DeviceArray
{
public:
  DeviceArray() = default;

  explicit DeviceArray(std::size_t count)
  {
    resize(count);
  }

  ~DeviceArray()
  {
    release();
  }

  DeviceArray(const DeviceArray &) = delete;
  DeviceArray & operator=(const DeviceArray &) = delete;

  DeviceArray(DeviceArray && other) noexcept
  : ptr_(std::exchange(other.ptr_, nullptr))
  , count_(std::exchange(other.count_, 0))
  {}

  DeviceArray & operator=(DeviceArray && other) noexcept
  {
    release();
    ptr_ = std::exchange(other.ptr_, nullptr);
    count_ = std::exchange(other.count_, 0);
    return *this;
  }

  /// Reallocates (contents lost) if count is larger than the current size. The caller makes sure
  /// no queued work still uses the old memory.
  void resize(std::size_t count)
  {
    if (count <= count_) {
      return;
    }
    release();
    void * ptr = nullptr;
    check(cudaMalloc(&ptr, count * sizeof(T)), "cudaMalloc");
    ptr_ = static_cast<T *>(ptr);
    count_ = count;
  }

  T * get() const
  {
    return ptr_;
  }

private:
  void release()
  {
    if (ptr_) {
      cudaFree(ptr_);
    }
    ptr_ = nullptr;
    count_ = 0;
  }

  T * ptr_ = nullptr;
  std::size_t count_ = 0;
};

/// Pinned host array of T.
template <typename T>
class PinnedArray
{
public:
  explicit PinnedArray(std::size_t count)
  {
    void * ptr = nullptr;
    check(cudaMallocHost(&ptr, count * sizeof(T)), "cudaMallocHost");
    ptr_ = static_cast<T *>(ptr);
  }

  ~PinnedArray()
  {
    cudaFreeHost(ptr_);
  }

  PinnedArray(const PinnedArray &) = delete;
  PinnedArray & operator=(const PinnedArray &) = delete;

  T * get() const
  {
    return ptr_;
  }

private:
  T * ptr_ = nullptr;
};

/// Everything about one camera (at one image size and calibration) that is constant.
struct Camera
{
  CropBox box;
  Eigen::Matrix3d intrinsics;  ///< full image
  std::vector<float> rays;  ///< (3, H, W) of the model input
  DeviceArray<int> start_x, start_y;
  DeviceArray<float> weights_x, weights_y;
  DeviceResampleWeights weights;
  DeviceArray<float> ray_features;  ///< (C, h, w) rays engine output
};

/// One encoded image kept for later requests.
struct CacheSlot
{
  std::string camera;  ///< camera (frame_id) name
  std::int64_t stamp_ns = 0;  ///< of the image
  std::string calibration;  ///< calibrationKey() of the intrinsics it was encoded with
  std::string camera_key;  ///< key into Pipeline::Impl::cameras
  std::uint64_t used = 0;  ///< request counter of the last use (0 = empty)
  float * features = nullptr;
  float * cls = nullptr;
};

/// A live frame preprocessed into a float16 model input, waiting to be asked for.
struct FrameSlot
{
  bool valid = false;
  std::int64_t stamp_ns = 0;
  std::string camera_key;
  DeviceArray<std::uint16_t> data;  ///< (3, H, W) float16
  cudaEvent_t written = nullptr;  ///< recorded on the frame stream after the preprocessing
  cudaEvent_t consumed = nullptr;  ///< recorded on the inference stream after the last read
  bool consumed_recorded = false;
};

/// The latest frames of one camera.
struct FrameRing
{
  std::vector<std::unique_ptr<FrameSlot>> slots;
  std::size_t next = 0;
};

std::string calibrationKey(const Eigen::Matrix3d & k)
{
  std::ostringstream key;
  key.precision(17);
  key << k(0, 0) << ',' << k(1, 1) << ',' << k(0, 2) << ',' << k(1, 2);
  return key.str();
}

std::string cameraKey(const std::string & camera, const CropBox & box, const Eigen::Matrix3d & k)
{
  std::ostringstream key;
  key.precision(17);
  key << camera << '|' << box.left << ',' << box.top << ',' << box.width << ',' << box.height << '|' << k(0, 0) << ','
      << k(1, 1) << ',' << k(0, 2) << ',' << k(1, 2);
  return key.str();
}

template <typename T>
DeviceArray<T> upload(const std::vector<T> & host, cudaStream_t stream)
{
  DeviceArray<T> out(host.size());
  check(cudaMemcpyAsync(out.get(), host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice, stream), "upload");
  return out;
}

}  // namespace

ModelInfo readModelInfo(const std::filesystem::path & path)
{
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("missing " + path.string() + " (export the model with scripts/export_onnx.py)");
  }
  // JSON is YAML.
  const YAML::Node doc = YAML::LoadFile(path.string());
  ModelInfo info;
  info.checkpoint = doc["checkpoint"].as<std::string>("");
  info.precision = doc["precision"].as<std::string>("");
  info.width = doc["width"].as<int>();
  info.height = doc["height"].as<int>();
  info.channels = doc["channels"].as<int>();
  info.max_views = doc["max_views"].as<int>();
  if (info.width % kPatch || info.height % kPatch || info.channels <= 0 || info.max_views < 2) {
    throw std::runtime_error(path.string() + ": bad model size");
  }
  return info;
}

struct Pipeline::Impl
{
  PipelineConfig config;
  ModelInfo model;
  LogFn log;
  cudaStream_t stream = nullptr;
  cudaEvent_t events[4] = {};
  std::unique_ptr<ImageDecoder> decoder;
  std::unique_ptr<TrtEngine> rays_engine;
  std::unique_ptr<TrtEngine> encoder;
  std::unique_ptr<TrtEngine> core;

  std::size_t image_size = 0;  // H * W
  std::size_t feature_size = 0;  // C * h * w

  DeviceArray<float> encoder_in;  // (max, 3, H, W)
  DeviceArray<float> encoder_features;  // (max, C, h, w)
  DeviceArray<float> encoder_cls;  // (max, C, 1)
  DeviceArray<float> core_features, core_cls, core_rays, core_depth, core_mask;
  DeviceArray<float> translations, quaternions;
  DeviceArray<float> scratch;  // horizontal resize pass
  std::size_t scratch_size = 0;
  DeviceArray<float> rays_in;  // (1, 3, H, W)
  std::unique_ptr<PinnedArray<float>> host_depth, host_mask, host_out;

  std::int64_t tolerance_ns = 0;

  // Cameras are created by predict() and addFrame(), from different threads.
  std::mutex cameras_mutex;
  std::unordered_map<std::string, std::unique_ptr<Camera>> cameras;
  DeviceArray<float> cache_features, cache_cls;
  std::vector<CacheSlot> cache;
  std::uint64_t request = 0;

  // Live frames (addFrame), preprocessed on their own stream.
  std::mutex frames_mutex;
  cudaStream_t frame_stream = nullptr;
  DeviceArray<float> frame_scratch;
  std::size_t frame_scratch_size = 0;
  std::unordered_map<std::string, FrameRing> rings;

  void info(const std::string & message) const
  {
    if (log) {
      log(2, message);
    }
  }

  /// The camera entry for an image of this size and calibration, made (and its rays encoded, on
  /// stream) the first time. Entries are never removed, so the reference stays valid.
  Camera & camera(
    const std::string & name, int width, int height, const Eigen::Matrix3d & k, std::string & key, cudaStream_t s)
  {
    CropBox box;
    try {
      box = cropBox(k, width, height, config.crop_bottom, model.width, model.height);
    } catch (const std::invalid_argument & e) {
      throw std::invalid_argument(name + ": " + e.what());
    }
    if (box.left < 0 || box.top < 0 || box.left + box.width > width || box.top + box.height > height) {
      throw std::invalid_argument(name + ": the crop box does not fit the image");
    }
    key = cameraKey(name, box, k);
    std::lock_guard<std::mutex> lock(cameras_mutex);
    auto found = cameras.find(key);
    if (found != cameras.end()) {
      return *found->second;
    }
    auto cam = std::make_unique<Camera>();
    cam->box = box;
    cam->intrinsics = k;
    const Eigen::Matrix3d model_k = modelIntrinsics(k, box, model.width, model.height);
    cam->rays = rayDirections(model_k, model.width, model.height);
    const ResampleWeights wx = antialiasBicubicWeights(box.width, model.width);
    const ResampleWeights wy = antialiasBicubicWeights(box.height, model.height);
    cam->start_x = upload(wx.start, s);
    cam->start_y = upload(wy.start, s);
    cam->weights_x = upload(wx.weights, s);
    cam->weights_y = upload(wy.weights, s);
    cam->weights = DeviceResampleWeights{
      wx.taps, wy.taps, cam->start_x.get(), cam->start_y.get(), cam->weights_x.get(), cam->weights_y.get()};
    // The ray encoding depends only on the camera: run the rays engine once.
    check(
      cudaMemcpyAsync(rays_in.get(), cam->rays.data(), cam->rays.size() * sizeof(float), cudaMemcpyHostToDevice, s),
      "rays upload");
    cam->ray_features.resize(feature_size);
    rays_engine->setInput("rays", {1, 3, model.height, model.width}, rays_in.get());
    rays_engine->setOutput("ray_features", cam->ray_features.get());
    rays_engine->enqueue(s);
    // The host vectors above are copied asynchronously, and the entry is used from other streams.
    check(cudaStreamSynchronize(s), "camera setup");
    info(
      "camera " + name + ": crop box " + std::to_string(box.width) + "x" + std::to_string(box.height) + " at (" +
      std::to_string(box.left) + ", " + std::to_string(box.top) + ") of " + std::to_string(width) + "x" +
      std::to_string(height));
    return *cameras.emplace(key, std::move(cam)).first->second;
  }

  const Camera & cameraAt(const std::string & key)
  {
    std::lock_guard<std::mutex> lock(cameras_mutex);
    return *cameras.at(key);
  }

  /// The encoded image of camera at stamp_ns (within the tolerance) with this calibration.
  CacheSlot * lookup(const std::string & camera, std::int64_t stamp_ns, const std::string & calibration)
  {
    CacheSlot * best = nullptr;
    for (auto & slot : cache) {
      if (
        slot.used && slot.camera == camera && slot.calibration == calibration &&
        std::llabs(slot.stamp_ns - stamp_ns) <= tolerance_ns &&
        (!best || std::llabs(slot.stamp_ns - stamp_ns) < std::llabs(best->stamp_ns - stamp_ns)))
      {
        best = &slot;
      }
    }
    return best;
  }

  /// The live frame of camera nearest to stamp_ns (within the tolerance). frames_mutex held.
  FrameSlot * liveFrame(const std::string & camera, std::int64_t stamp_ns)
  {
    const auto ring = rings.find(camera);
    if (ring == rings.end()) {
      return nullptr;
    }
    FrameSlot * best = nullptr;
    for (auto & slot : ring->second.slots) {
      if (
        slot->valid && std::llabs(slot->stamp_ns - stamp_ns) <= tolerance_ns &&
        (!best || std::llabs(slot->stamp_ns - stamp_ns) < std::llabs(best->stamp_ns - stamp_ns)))
      {
        best = slot.get();
      }
    }
    return best;
  }

  /// The least recently used slot not used by this request, or nullptr.
  CacheSlot * evictable()
  {
    CacheSlot * best = nullptr;
    for (auto & slot : cache) {
      if (slot.used != request && (!best || slot.used < best->used)) {
        best = &slot;
      }
    }
    return best;
  }
};

Pipeline::Pipeline(const PipelineConfig & config, const LogFn & log)
: impl_(std::make_unique<Impl>())
{
  auto & d = *impl_;
  d.config = config;
  d.log = log;
  d.model = readModelInfo(config.model_dir / "export.json");
  const auto & m = d.model;
  const std::int64_t h = m.height / kPatch;
  const std::int64_t w = m.width / kPatch;
  const std::int64_t c = m.channels;
  const std::int64_t n = m.max_views;
  d.image_size = static_cast<std::size_t>(m.width) * m.height;
  d.feature_size = static_cast<std::size_t>(c * h * w);

  d.tolerance_ns = static_cast<std::int64_t>(config.stamp_tolerance * 1e9);
  check(cudaStreamCreateWithFlags(&d.stream, cudaStreamNonBlocking), "cudaStreamCreate");
  check(cudaStreamCreateWithFlags(&d.frame_stream, cudaStreamNonBlocking), "cudaStreamCreate");
  for (auto & event : d.events) {
    check(cudaEventCreate(&event), "cudaEventCreate");
  }
  d.decoder = std::make_unique<ImageDecoder>(d.stream);

  const auto & dir = config.model_dir;
  const auto & cache = config.engine_cache_dir;
  const Shape image = {3, m.height, m.width};
  auto batch = [](std::int64_t b, Shape s) {
    s.insert(s.begin(), b);
    return s;
  };
  d.info(
    "model " + m.checkpoint + " (" + m.precision + "), " + std::to_string(m.width) + "x" + std::to_string(m.height) +
    ", up to " + std::to_string(n) + " views");
  d.rays_engine = TrtEngine::loadOrBuild(
    dir / "rays.onnx", cache, {{"rays", {batch(1, image), batch(1, image), batch(1, image)}}}, log);
  d.encoder = TrtEngine::loadOrBuild(
    dir / "encoder.onnx",
    cache,
    {{"images", {batch(1, image), batch(std::min<std::int64_t>(8, n), image), batch(n, image)}}},
    log);
  const auto views = [&](std::int64_t v) {
    return std::map<std::string, Shape>{
      {"features", {v, c, h, w}},
      {"cls", {v, c, 1}},
      {"ray_features", {v, c, h, w}},
      {"depth", {v, 1, m.height, m.width}},
      {"depth_mask", {v}}};
  };
  std::map<std::string, ShapeRange> core_profile;
  for (const auto & [name, shape] : views(2)) {
    core_profile[name] = {shape, views(n).at(name), views(n).at(name)};
  }
  d.core = TrtEngine::loadOrBuild(dir / "core.onnx", cache, core_profile, log);

  const auto views_n = static_cast<std::size_t>(n);
  d.encoder_in.resize(views_n * 3 * d.image_size);
  d.encoder_features.resize(views_n * d.feature_size);
  d.encoder_cls.resize(views_n * c);
  d.core_features.resize(views_n * d.feature_size);
  d.core_cls.resize(views_n * c);
  d.core_rays.resize(views_n * d.feature_size);
  d.core_depth.resize(views_n * d.image_size);
  d.core_mask.resize(views_n);
  d.translations.resize(views_n * 3);
  d.quaternions.resize(views_n * 4);
  d.rays_in.resize(3 * d.image_size);
  d.host_depth = std::make_unique<PinnedArray<float>>(views_n * d.image_size);
  d.host_mask = std::make_unique<PinnedArray<float>>(views_n);
  d.host_out = std::make_unique<PinnedArray<float>>(views_n * 7);

  const auto slots = static_cast<std::size_t>(std::max(config.encoder_cache_views, 0));
  if (slots) {
    d.cache_features.resize(slots * d.feature_size);
    d.cache_cls.resize(slots * c);
  }
  d.cache.resize(slots);
  for (std::size_t i = 0; i < slots; ++i) {
    d.cache[i].features = d.cache_features.get() + i * d.feature_size;
    d.cache[i].cls = d.cache_cls.get() + i * c;
  }
}

Pipeline::~Pipeline()
{
  auto & d = *impl_;
  if (d.stream) {
    cudaStreamSynchronize(d.stream);
  }
  if (d.frame_stream) {
    cudaStreamSynchronize(d.frame_stream);
  }
  for (auto & [camera, ring] : d.rings) {
    for (auto & slot : ring.slots) {
      cudaEventDestroy(slot->written);
      cudaEventDestroy(slot->consumed);
    }
  }
  d.rings.clear();
  d.cameras.clear();
  d.decoder.reset();
  d.core.reset();
  d.encoder.reset();
  d.rays_engine.reset();
  for (auto & event : d.events) {
    if (event) {
      cudaEventDestroy(event);
    }
  }
  if (d.frame_stream) {
    cudaStreamDestroy(d.frame_stream);
  }
  if (d.stream) {
    cudaStreamDestroy(d.stream);
  }
}

const ModelInfo & Pipeline::model() const
{
  return impl_->model;
}

void * Pipeline::frameStream() const
{
  return impl_->frame_stream;
}

void Pipeline::addFrame(
  const std::string & camera, std::int64_t stamp_ns, const Eigen::Matrix3d & intrinsics, const GpuFrame & frame)
{
  auto & d = *impl_;
  const auto & m = d.model;
  if (d.config.frame_buffer_size <= 0) {
    return;
  }
  std::string camera_key;
  const Camera & cam = d.camera(camera, frame.width, frame.height, intrinsics, camera_key, d.frame_stream);

  std::lock_guard<std::mutex> lock(d.frames_mutex);
  const std::size_t scratch = static_cast<std::size_t>(cam.box.height) * m.width * 3;
  if (scratch > d.frame_scratch_size) {
    check(cudaStreamSynchronize(d.frame_stream), "frame scratch resize");
    d.frame_scratch.resize(scratch);
    d.frame_scratch_size = scratch;
  }
  FrameRing & ring = d.rings[camera];
  if (ring.slots.empty()) {
    for (int i = 0; i < d.config.frame_buffer_size; ++i) {
      auto slot = std::make_unique<FrameSlot>();
      slot->data.resize(3 * d.image_size);
      check(cudaEventCreateWithFlags(&slot->written, cudaEventDisableTiming), "cudaEventCreate");
      check(cudaEventCreateWithFlags(&slot->consumed, cudaEventDisableTiming), "cudaEventCreate");
      ring.slots.push_back(std::move(slot));
    }
  }
  FrameSlot & slot = *ring.slots[ring.next];
  ring.next = (ring.next + 1) % ring.slots.size();
  // A request may still be reading the oldest frame.
  if (slot.consumed_recorded) {
    check(cudaStreamWaitEvent(d.frame_stream, slot.consumed, 0), "cudaStreamWaitEvent");
  }
  slot.valid = false;
  launchModelImageHalf(
    frame.rgb,
    frame.pitch,
    frame.bgr,
    cam.box,
    cam.weights,
    m.width,
    m.height,
    d.frame_scratch.get(),
    slot.data.get(),
    d.frame_stream);
  check(cudaGetLastError(), "frame preprocessing");
  check(cudaEventRecord(slot.written, d.frame_stream), "cudaEventRecord");
  slot.stamp_ns = stamp_ns;
  slot.camera_key = camera_key;
  slot.valid = true;
}

Prediction Pipeline::predict(const std::vector<ViewInput> & views)
{
  auto & d = *impl_;
  const auto wall_start = std::chrono::steady_clock::now();
  const auto & m = d.model;
  const std::size_t count = views.size();
  if (count < 2 || count > static_cast<std::size_t>(m.max_views)) {
    throw std::invalid_argument(
      std::to_string(count) + " images; the engines take 2 to " + std::to_string(m.max_views));
  }
  ++d.request;
  const std::size_t channels = static_cast<std::size_t>(m.channels);
  const std::size_t feature_bytes = d.feature_size * sizeof(float);
  const std::size_t cls_bytes = channels * sizeof(float);

  // Which images still need the encoder (each distinct image once), and where they come from:
  // the request's data, or the live frames for an image sent without data.
  std::vector<std::string> camera_keys(count);
  std::vector<std::int64_t> stamps(count);  // of the image actually used
  std::vector<std::string> calibrations(count);
  std::vector<CacheSlot *> cached(count, nullptr);
  std::vector<std::size_t> to_encode;  // first view index of each distinct new image
  std::vector<int> encoded_index(count, -1);  // view -> batch item of the encoder
  std::unordered_map<std::string, int> batch_of;
  for (std::size_t i = 0; i < count; ++i) {
    const auto & view = views[i];
    stamps[i] = view.stamp_ns;
    calibrations[i] = calibrationKey(view.intrinsics);
    if ((cached[i] = d.lookup(view.camera, view.stamp_ns, calibrations[i]))) {
      cached[i]->used = d.request;
      camera_keys[i] = cached[i]->camera_key;
      stamps[i] = cached[i]->stamp_ns;
      continue;
    }
    const std::string key = view.camera + '|' + std::to_string(view.stamp_ns) + '|' + calibrations[i];
    const auto found = batch_of.find(key);
    if (found != batch_of.end()) {
      encoded_index[i] = found->second;
      continue;
    }
    encoded_index[i] = static_cast<int>(to_encode.size());
    batch_of.emplace(key, encoded_index[i]);
    to_encode.push_back(i);
  }

  check(cudaEventRecord(d.events[0], d.stream), "event");
  // Live frames: already preprocessed on the frame stream; copied (float16 -> float32) into the
  // encoder batch while the slot cannot be overwritten.
  std::size_t live = 0;
  {
    std::lock_guard<std::mutex> lock(d.frames_mutex);
    std::vector<std::size_t> missing;
    std::vector<FrameSlot *> slots(to_encode.size(), nullptr);
    for (std::size_t j = 0; j < to_encode.size(); ++j) {
      const auto & view = views[to_encode[j]];
      if (view.image.size == 0 && !(slots[j] = d.liveFrame(view.camera, view.stamp_ns))) {
        missing.push_back(to_encode[j]);
      }
    }
    if (!missing.empty()) {
      throw MissingImages(missing);
    }
    for (std::size_t j = 0; j < to_encode.size(); ++j) {
      FrameSlot * slot = slots[j];
      if (!slot) {
        continue;
      }
      check(cudaStreamWaitEvent(d.stream, slot->written, 0), "cudaStreamWaitEvent");
      launchHalfToFloat(slot->data.get(), d.encoder_in.get() + j * 3 * d.image_size, 3 * d.image_size, d.stream);
      check(cudaEventRecord(slot->consumed, d.stream), "cudaEventRecord");
      slot->consumed_recorded = true;
      for (std::size_t i = 0; i < count; ++i) {
        if (encoded_index[i] == static_cast<int>(j)) {
          camera_keys[i] = slot->camera_key;
          stamps[i] = slot->stamp_ns;
        }
      }
      ++live;
    }
  }

  // Images in the request: decoded on the GPU, then cropped and resized.
  std::vector<std::size_t> decode_items;  // batch items
  std::vector<EncodedImage> encoded_images;
  for (std::size_t j = 0; j < to_encode.size(); ++j) {
    if (views[to_encode[j]].image.size) {
      decode_items.push_back(j);
      encoded_images.push_back(views[to_encode[j]].image);
    }
  }
  const auto images = d.decoder->decode(encoded_images);
  for (std::size_t k = 0; k < decode_items.size(); ++k) {
    const std::size_t j = decode_items[k];
    const auto & view = views[to_encode[j]];
    std::string camera_key;
    const Camera & cam =
      d.camera(view.camera, images[k].width, images[k].height, view.intrinsics, camera_key, d.stream);
    for (std::size_t i = 0; i < count; ++i) {
      if (encoded_index[i] == static_cast<int>(j)) {
        camera_keys[i] = camera_key;
      }
    }
    const std::size_t scratch = static_cast<std::size_t>(cam.box.height) * m.width * 3;
    if (scratch > d.scratch_size) {
      check(cudaStreamSynchronize(d.stream), "scratch resize");
      d.scratch.resize(scratch);
      d.scratch_size = scratch;
    }
    launchModelImage(
      images[k].rgb,
      images[k].pitch,
      false,
      cam.box,
      cam.weights,
      m.width,
      m.height,
      d.scratch.get(),
      d.encoder_in.get() + j * 3 * d.image_size,
      d.stream);
  }
  check(cudaGetLastError(), "preprocess kernels");

  // Ray encodings and lidar depth of every view.
  float * depth = d.host_depth->get();
  float * mask = d.host_mask->get();
  for (std::size_t i = 0; i < count; ++i) {
    const Camera & cam = d.cameraAt(camera_keys[i]);
    check(
      cudaMemcpyAsync(
        d.core_rays.get() + i * d.feature_size,
        cam.ray_features.get(),
        feature_bytes,
        cudaMemcpyDeviceToDevice,
        d.stream),
      "rays copy");
    float * out = depth + i * d.image_size;
    const auto & view = views[i];
    if (view.points && view.point_count) {
      lidarDepth(
        view.points,
        view.point_count,
        view.point_stride,
        cam.intrinsics,
        cam.box,
        m.width,
        m.height,
        cam.rays.data() + 2 * d.image_size,
        out);
      mask[i] = 1.0f;
    } else {
      std::fill(out, out + d.image_size, 0.0f);
      mask[i] = 0.0f;
    }
  }
  check(
    cudaMemcpyAsync(d.core_depth.get(), depth, count * d.image_size * sizeof(float), cudaMemcpyHostToDevice, d.stream),
    "depth upload");
  check(cudaMemcpyAsync(d.core_mask.get(), mask, count * sizeof(float), cudaMemcpyHostToDevice, d.stream), "mask");
  check(cudaEventRecord(d.events[1], d.stream), "event");

  // Encoder, for the new images only.
  const std::int64_t batch = static_cast<std::int64_t>(to_encode.size());
  if (batch) {
    d.encoder->setInput("images", {batch, 3, m.height, m.width}, d.encoder_in.get());
    d.encoder->setOutput("features", d.encoder_features.get());
    d.encoder->setOutput("cls", d.encoder_cls.get());
    d.encoder->enqueue(d.stream);
  }
  check(cudaEventRecord(d.events[2], d.stream), "event");
  for (std::size_t j = 0; j < to_encode.size(); ++j) {
    const float * features = d.encoder_features.get() + j * d.feature_size;
    const float * cls = d.encoder_cls.get() + j * channels;
    if (CacheSlot * slot = d.evictable()) {
      const std::size_t i = to_encode[j];
      slot->camera = views[i].camera;
      slot->stamp_ns = stamps[i];
      slot->calibration = calibrations[i];
      slot->camera_key = camera_keys[i];
      slot->used = d.request;
      check(cudaMemcpyAsync(slot->features, features, feature_bytes, cudaMemcpyDeviceToDevice, d.stream), "cache copy");
      check(cudaMemcpyAsync(slot->cls, cls, cls_bytes, cudaMemcpyDeviceToDevice, d.stream), "cache copy");
    }
  }
  for (std::size_t i = 0; i < count; ++i) {
    const float * features =
      cached[i] ? cached[i]->features : d.encoder_features.get() + encoded_index[i] * d.feature_size;
    const float * cls = cached[i] ? cached[i]->cls : d.encoder_cls.get() + encoded_index[i] * channels;
    check(
      cudaMemcpyAsync(
        d.core_features.get() + i * d.feature_size, features, feature_bytes, cudaMemcpyDeviceToDevice, d.stream),
      "features copy");
    check(
      cudaMemcpyAsync(d.core_cls.get() + i * channels, cls, cls_bytes, cudaMemcpyDeviceToDevice, d.stream), "cls copy");
  }

  // Multi-view transformer and pose heads.
  const auto v = static_cast<std::int64_t>(count);
  const auto c = static_cast<std::int64_t>(m.channels);
  const std::int64_t h = m.height / kPatch;
  const std::int64_t w = m.width / kPatch;
  d.core->setInput("features", {v, c, h, w}, d.core_features.get());
  d.core->setInput("cls", {v, c, 1}, d.core_cls.get());
  d.core->setInput("ray_features", {v, c, h, w}, d.core_rays.get());
  d.core->setInput("depth", {v, 1, m.height, m.width}, d.core_depth.get());
  d.core->setInput("depth_mask", {v}, d.core_mask.get());
  d.core->setOutput("translations", d.translations.get());
  d.core->setOutput("quaternions", d.quaternions.get());
  d.core->enqueue(d.stream);
  check(cudaEventRecord(d.events[3], d.stream), "event");
  float * out = d.host_out->get();
  check(
    cudaMemcpyAsync(out, d.translations.get(), count * 3 * sizeof(float), cudaMemcpyDeviceToHost, d.stream),
    "download");
  check(
    cudaMemcpyAsync(out + count * 3, d.quaternions.get(), count * 4 * sizeof(float), cudaMemcpyDeviceToHost, d.stream),
    "download");
  check(cudaStreamSynchronize(d.stream), "inference");

  Prediction prediction;
  for (std::size_t i = 0; i < count; ++i) {
    const float * t = out + 3 * i;
    const float * q = out + 3 * count + 4 * i;  // x, y, z, w
    Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
    if (!(rotation.norm() > 0.0) || !std::isfinite(t[0]) || !std::isfinite(t[1]) || !std::isfinite(t[2])) {
      throw std::runtime_error("the model returned an invalid pose for view " + std::to_string(i));
    }
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = rotation.normalized().toRotationMatrix();
    pose.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
    prediction.world_from_cameras.push_back(pose);
  }
  float ms = 0.0f;
  cudaEventElapsedTime(&ms, d.events[0], d.events[1]);
  prediction.timing.preprocess_ms = ms;
  cudaEventElapsedTime(&ms, d.events[1], d.events[2]);
  prediction.timing.encoder_ms = ms;
  cudaEventElapsedTime(&ms, d.events[2], d.events[3]);
  prediction.timing.core_ms = ms;
  prediction.timing.encoded = to_encode.size();
  prediction.timing.live = live;
  prediction.timing.total_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall_start).count();
  return prediction;
}

}  // namespace wato::perception::map_anything
