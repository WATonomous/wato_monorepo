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

#include <cuda_fp16.h>
#include <cuda_runtime.h>

#include <cstdint>

#include "map_anything/image_kernels.hpp"

namespace wato::perception::map_anything
{

namespace
{

/// Horizontal pass: crop rows of the RGB image -> (box_h, model_w, 3) floats in [0, 1].
__global__ void horizontalKernel(
  const std::uint8_t * rgb,
  std::size_t pitch,
  int left,
  int top,
  int box_h,
  int model_w,
  const int * start,
  const float * weights,
  int taps,
  bool bgr,
  float * scratch)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= model_w || y >= box_h) {
    return;
  }
  const std::uint8_t * row = rgb + static_cast<std::size_t>(top + y) * pitch + 3 * static_cast<std::size_t>(left);
  const float * w = weights + static_cast<std::size_t>(x) * taps;
  const int s = start[x];
  float r = 0.f;
  float g = 0.f;
  float b = 0.f;
  for (int k = 0; k < taps; ++k) {
    const float wk = w[k];
    if (wk == 0.f) {
      continue;
    }
    const std::uint8_t * p = row + 3 * (s + k);
    r += wk * p[0];
    g += wk * p[1];
    b += wk * p[2];
  }
  float * out = scratch + (static_cast<std::size_t>(y) * model_w + x) * 3;
  constexpr float inv = 1.f / 255.f;
  out[0] = (bgr ? b : r) * inv;
  out[1] = g * inv;
  out[2] = (bgr ? r : b) * inv;
}

__device__ inline void store(float * out, std::size_t i, float v)
{
  out[i] = v;
}

__device__ inline void store(__half * out, std::size_t i, float v)
{
  out[i] = __float2half_rn(v);
}

/// Vertical pass: (box_h, model_w, 3) -> (3, model_h, model_w), clamped and normalized.
template <typename T>
__global__ void verticalKernel(
  const float * scratch,
  int model_w,
  int model_h,
  const int * start,
  const float * weights,
  int taps,
  float mean0,
  float mean1,
  float mean2,
  float std0,
  float std1,
  float std2,
  T * out)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= model_w || y >= model_h) {
    return;
  }
  const float * w = weights + static_cast<std::size_t>(y) * taps;
  const int s = start[y];
  float acc[3] = {0.f, 0.f, 0.f};
  for (int k = 0; k < taps; ++k) {
    const float wk = w[k];
    if (wk == 0.f) {
      continue;
    }
    const float * p = scratch + (static_cast<std::size_t>(s + k) * model_w + x) * 3;
    acc[0] += wk * p[0];
    acc[1] += wk * p[1];
    acc[2] += wk * p[2];
  }
  const float mean[3] = {mean0, mean1, mean2};
  const float stdev[3] = {std0, std1, std2};
  const std::size_t plane = static_cast<std::size_t>(model_w) * model_h;
  const std::size_t i = static_cast<std::size_t>(y) * model_w + x;
  for (int c = 0; c < 3; ++c) {
    store(out, c * plane + i, (fminf(fmaxf(acc[c], 0.f), 1.f) - mean[c]) / stdev[c]);
  }
}

__global__ void halfToFloatKernel(const __half * in, float * out, std::size_t count)
{
  const std::size_t i = static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if (i < count) {
    out[i] = __half2float(in[i]);
  }
}

template <typename T>
void launch(
  const std::uint8_t * rgb,
  std::size_t pitch,
  bool bgr,
  const CropBox & box,
  const DeviceResampleWeights & weights,
  int model_width,
  int model_height,
  float * scratch,
  T * out,
  cudaStream_t s)
{
  const dim3 block(32, 8);
  const dim3 grid_h((model_width + block.x - 1) / block.x, (box.height + block.y - 1) / block.y);
  horizontalKernel<<<grid_h, block, 0, s>>>(
    rgb,
    pitch,
    box.left,
    box.top,
    box.height,
    model_width,
    weights.start_x,
    weights.weights_x,
    weights.taps_x,
    bgr,
    scratch);
  const dim3 grid_v((model_width + block.x - 1) / block.x, (model_height + block.y - 1) / block.y);
  verticalKernel<T><<<grid_v, block, 0, s>>>(
    scratch,
    model_width,
    model_height,
    weights.start_y,
    weights.weights_y,
    weights.taps_y,
    kImageMean[0],
    kImageMean[1],
    kImageMean[2],
    kImageStd[0],
    kImageStd[1],
    kImageStd[2],
    out);
}

}  // namespace

void launchModelImage(
  const std::uint8_t * rgb,
  std::size_t pitch,
  bool bgr,
  const CropBox & box,
  const DeviceResampleWeights & weights,
  int model_width,
  int model_height,
  float * scratch,
  float * out,
  void * stream)
{
  launch(rgb, pitch, bgr, box, weights, model_width, model_height, scratch, out, static_cast<cudaStream_t>(stream));
}

void launchModelImageHalf(
  const std::uint8_t * rgb,
  std::size_t pitch,
  bool bgr,
  const CropBox & box,
  const DeviceResampleWeights & weights,
  int model_width,
  int model_height,
  float * scratch,
  void * out,
  void * stream)
{
  launch(
    rgb,
    pitch,
    bgr,
    box,
    weights,
    model_width,
    model_height,
    scratch,
    static_cast<__half *>(out),
    static_cast<cudaStream_t>(stream));
}

void launchHalfToFloat(const void * in, float * out, std::size_t count, void * stream)
{
  const unsigned threads = 256;
  const auto blocks = static_cast<unsigned>((count + threads - 1) / threads);
  halfToFloatKernel<<<blocks, threads, 0, static_cast<cudaStream_t>(stream)>>>(
    static_cast<const __half *>(in), out, count);
}

}  // namespace wato::perception::map_anything
