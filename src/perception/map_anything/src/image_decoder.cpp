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

#include "map_anything/image_decoder.hpp"

#include <cuda_runtime.h>
#include <nvjpeg.h>

#include <algorithm>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace wato::perception::map_anything
{

namespace
{

void check(nvjpegStatus_t status, const char * what)
{
  if (status != NVJPEG_STATUS_SUCCESS) {
    throw std::runtime_error(std::string("nvJPEG ") + what + " failed (status " + std::to_string(status) + ")");
  }
}

void check(cudaError_t status, const char * what)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(status));
  }
}

bool isJpeg(const EncodedImage & image)
{
  return image.size > 3 && image.data[0] == 0xFF && image.data[1] == 0xD8 && image.data[2] == 0xFF;
}

/// A device buffer that only grows.
struct Buffer
{
  std::uint8_t * ptr = nullptr;
  std::size_t capacity = 0;

  void reserve(std::size_t bytes)
  {
    if (bytes <= capacity) {
      return;
    }
    if (ptr) {
      cudaFree(ptr);
    }
    check(cudaMalloc(&ptr, bytes), "cudaMalloc");
    capacity = bytes;
  }

  ~Buffer()
  {
    if (ptr) {
      cudaFree(ptr);
    }
  }
};

}  // namespace

/// Decoder state of one image slot. nvJPEG's decoupled API splits a decode into a CPU phase
/// (Huffman decoding, here run in parallel threads, one per image) and GPU phases.
struct Slot
{
  nvjpegJpegState_t state = nullptr;
  nvjpegBufferPinned_t pinned = nullptr;
  nvjpegBufferDevice_t device = nullptr;
  nvjpegJpegStream_t stream = nullptr;
  Buffer output;
};

struct ImageDecoder::Impl
{
  cudaStream_t stream = nullptr;
  nvjpegHandle_t handle = nullptr;
  nvjpegJpegDecoder_t decoder = nullptr;
  nvjpegDecodeParams_t params = nullptr;
  std::vector<std::unique_ptr<Slot>> slots;
  std::vector<cv::Mat> host;  // CPU-decoded images, alive until their upload completes

  Slot & slot(std::size_t i)
  {
    while (slots.size() <= i) {
      auto s = std::make_unique<Slot>();
      check(nvjpegDecoderStateCreate(handle, decoder, &s->state), "decoder state");
      check(nvjpegBufferPinnedCreate(handle, nullptr, &s->pinned), "pinned buffer");
      check(nvjpegBufferDeviceCreate(handle, nullptr, &s->device), "device buffer");
      check(nvjpegStateAttachPinnedBuffer(s->state, s->pinned), "attach pinned buffer");
      check(nvjpegStateAttachDeviceBuffer(s->state, s->device), "attach device buffer");
      check(nvjpegJpegStreamCreate(handle, &s->stream), "stream");
      slots.push_back(std::move(s));
    }
    return *slots[i];
  }
};

ImageDecoder::ImageDecoder(void * stream)
: impl_(std::make_unique<Impl>())
{
  impl_->stream = static_cast<cudaStream_t>(stream);
  check(nvjpegCreateEx(NVJPEG_BACKEND_DEFAULT, nullptr, nullptr, NVJPEG_FLAGS_DEFAULT, &impl_->handle), "create");
  check(nvjpegDecoderCreate(impl_->handle, NVJPEG_BACKEND_HYBRID, &impl_->decoder), "decoder");
  check(nvjpegDecodeParamsCreate(impl_->handle, &impl_->params), "params");
  check(nvjpegDecodeParamsSetOutputFormat(impl_->params, NVJPEG_OUTPUT_RGBI), "output format");
}

ImageDecoder::~ImageDecoder()
{
  auto & d = *impl_;
  if (d.stream) {
    cudaStreamSynchronize(d.stream);
  }
  for (auto & s : d.slots) {
    nvjpegJpegStreamDestroy(s->stream);
    nvjpegJpegStateDestroy(s->state);
    nvjpegBufferDeviceDestroy(s->device);
    nvjpegBufferPinnedDestroy(s->pinned);
  }
  d.slots.clear();
  if (d.params) {
    nvjpegDecodeParamsDestroy(d.params);
  }
  if (d.decoder) {
    nvjpegDecoderDestroy(d.decoder);
  }
  if (d.handle) {
    nvjpegDestroy(d.handle);
  }
}

std::vector<DeviceImage> ImageDecoder::decode(const std::vector<EncodedImage> & images)
{
  auto & d = *impl_;
  // The previous request may still be using the slots' buffers on the stream.
  check(cudaStreamSynchronize(d.stream), "cudaStreamSynchronize");
  d.host.clear();
  for (std::size_t i = 0; i < images.size(); ++i) {
    d.slot(i);
  }
  std::vector<DeviceImage> out(images.size());

  // CPU phase of every JPEG in parallel.
  std::vector<std::future<void>> parsing;
  for (std::size_t i = 0; i < images.size(); ++i) {
    if (!isJpeg(images[i])) {
      continue;
    }
    parsing.push_back(std::async(std::launch::async, [&d, &images, &out, i] {
      Slot & s = *d.slots[i];
      if (nvjpegJpegStreamParse(d.handle, images[i].data, images[i].size, 0, 0, s.stream) != NVJPEG_STATUS_SUCCESS) {
        throw std::runtime_error("cannot parse the JPEG of image " + std::to_string(i));
      }
      unsigned int width = 0;
      unsigned int height = 0;
      check(nvjpegJpegStreamGetFrameDimensions(s.stream, &width, &height), "frame dimensions");
      const std::size_t pitch = 3 * static_cast<std::size_t>(width);
      s.output.reserve(pitch * height);
      out[i] = DeviceImage{s.output.ptr, pitch, static_cast<int>(width), static_cast<int>(height)};
      if (nvjpegDecodeJpegHost(d.handle, d.decoder, s.state, d.params, s.stream) != NVJPEG_STATUS_SUCCESS) {
        throw std::runtime_error("cannot decode the JPEG of image " + std::to_string(i));
      }
    }));
  }
  for (auto & job : parsing) {
    job.get();  // rethrows a worker's exception
  }
  // GPU phases, in order on the stream.
  for (std::size_t i = 0; i < images.size(); ++i) {
    if (!isJpeg(images[i])) {
      continue;
    }
    Slot & s = *d.slots[i];
    check(nvjpegDecodeJpegTransferToDevice(d.handle, d.decoder, s.state, s.stream, d.stream), "transfer");
    nvjpegImage_t destination{};
    destination.channel[0] = s.output.ptr;
    destination.pitch[0] = out[i].pitch;
    check(nvjpegDecodeJpegDevice(d.handle, d.decoder, s.state, &destination, d.stream), "device decode");
  }

  // Anything else on the CPU.
  for (std::size_t i = 0; i < images.size(); ++i) {
    if (isJpeg(images[i])) {
      continue;
    }
    const std::vector<std::uint8_t> bytes(images[i].data, images[i].data + images[i].size);
    cv::Mat bgr = cv::imdecode(bytes, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      throw std::runtime_error("cannot decode image " + std::to_string(i) + " (format '" + images[i].format + "')");
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    auto & buffer = d.slots[i]->output;
    const std::size_t pitch = 3 * static_cast<std::size_t>(rgb.cols);
    buffer.reserve(pitch * rgb.rows);
    check(
      cudaMemcpy2DAsync(buffer.ptr, pitch, rgb.data, rgb.step, pitch, rgb.rows, cudaMemcpyHostToDevice, d.stream),
      "image upload");
    out[i] = DeviceImage{buffer.ptr, pitch, rgb.cols, rgb.rows};
    d.host.push_back(std::move(rgb));
  }
  return out;
}

}  // namespace wato::perception::map_anything
