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

#include "map_anything/preprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace wato::perception::map_anything
{

namespace
{

/// Python's round(): half to even (the default floating-point rounding mode).
int roundHalfEven(double value)
{
  return static_cast<int>(std::nearbyint(value));
}

/// PIL / PyTorch antialias cubic filter, a = -0.5.
float cubic(float x)
{
  constexpr float a = -0.5f;
  x = std::abs(x);
  if (x < 1.0f) {
    return ((a + 2.0f) * x - (a + 3.0f)) * x * x + 1.0f;
  }
  if (x < 2.0f) {
    return (((x - 5.0f) * x + 8.0f) * x - 4.0f) * a;
  }
  return 0.0f;
}

}  // namespace

CropBox cropBox(
  const Eigen::Matrix3d & intrinsics,
  int image_width,
  int image_height,
  int crop_bottom,
  int model_width,
  int model_height)
{
  const double cx = intrinsics(0, 2);
  const double cy = intrinsics(1, 2);
  double half_w = std::min(cx, image_width - cx);
  double half_h = std::min(cy, image_height - crop_bottom - cy);
  if (half_w <= 0.0 || half_h <= 0.0) {
    throw std::invalid_argument("the principal point is outside the image that would remain");
  }
  const double aspect = static_cast<double>(model_width) / model_height;
  if (half_w / half_h > aspect) {
    half_w = half_h * aspect;
  } else {
    half_h = half_w / aspect;
  }
  return CropBox{
    roundHalfEven(cx - half_w), roundHalfEven(cy - half_h), roundHalfEven(2.0 * half_w), roundHalfEven(2.0 * half_h)};
}

Eigen::Matrix3d modelIntrinsics(
  const Eigen::Matrix3d & intrinsics, const CropBox & box, int model_width, int model_height)
{
  const double sx = static_cast<double>(model_width) / box.width;
  const double sy = static_cast<double>(model_height) / box.height;
  Eigen::Matrix3d out = Eigen::Matrix3d::Zero();
  out(0, 0) = intrinsics(0, 0) * sx;
  out(1, 1) = intrinsics(1, 1) * sy;
  out(0, 2) = (intrinsics(0, 2) - box.left) * sx;
  out(1, 2) = (intrinsics(1, 2) - box.top) * sy;
  out(2, 2) = 1.0;
  return out;
}

ResampleWeights antialiasBicubicWeights(int input_size, int output_size)
{
  // As PyTorch's _compute_indices_min_size_weights_aa (align_corners=False, interp_size 4), in
  // float32 as PyTorch computes it for float images.
  const float scale = static_cast<float>(input_size) / static_cast<float>(output_size);
  const float support = scale >= 1.0f ? 2.0f * scale : 2.0f;
  const float inv_scale = scale >= 1.0f ? 1.0f / scale : 1.0f;
  ResampleWeights out;
  out.taps = static_cast<int>(std::ceil(support)) * 2 + 1;
  out.start.resize(output_size);
  out.weights.assign(static_cast<std::size_t>(output_size) * out.taps, 0.0f);
  for (int i = 0; i < output_size; ++i) {
    const float center = scale * (static_cast<float>(i) + 0.5f);
    const int lo = std::max(static_cast<int>(center - support + 0.5f), 0);
    const int size = std::min(std::min(static_cast<int>(center + support + 0.5f), input_size) - lo, out.taps);
    float * w = out.weights.data() + static_cast<std::size_t>(i) * out.taps;
    float total = 0.0f;
    for (int j = 0; j < size; ++j) {
      w[j] = cubic((static_cast<float>(j + lo) - center + 0.5f) * inv_scale);
      total += w[j];
    }
    out.start[i] = lo;
    if (total != 0.0f) {
      for (int j = 0; j < size; ++j) {
        w[j] /= total;
      }
    }
  }
  return out;
}

std::vector<float> rayDirections(const Eigen::Matrix3d & model_intrinsics, int model_width, int model_height)
{
  const float fx = static_cast<float>(model_intrinsics(0, 0));
  const float fy = static_cast<float>(model_intrinsics(1, 1));
  const float cx = static_cast<float>(model_intrinsics(0, 2));
  const float cy = static_cast<float>(model_intrinsics(1, 2));
  const std::size_t plane = static_cast<std::size_t>(model_width) * model_height;
  std::vector<float> rays(3 * plane);
  for (int v = 0; v < model_height; ++v) {
    for (int u = 0; u < model_width; ++u) {
      const float x = (static_cast<float>(u) - cx) / fx;
      const float y = (static_cast<float>(v) - cy) / fy;
      const float norm = std::sqrt(x * x + y * y + 1.0f);
      const std::size_t i = static_cast<std::size_t>(v) * model_width + u;
      rays[i] = x / norm;
      rays[plane + i] = y / norm;
      rays[2 * plane + i] = 1.0f / norm;
    }
  }
  return rays;
}

void lidarDepth(
  const std::uint8_t * points,
  std::size_t count,
  std::size_t point_stride,
  const Eigen::Matrix3d & intrinsics,
  const CropBox & box,
  int model_width,
  int model_height,
  const float * ray_z,
  float * out)
{
  const double fx = intrinsics(0, 0);
  const double fy = intrinsics(1, 1);
  const double cx = intrinsics(0, 2);
  const double cy = intrinsics(1, 2);
  // Nearest point per crop pixel (0 = none).
  std::vector<double> crop(static_cast<std::size_t>(box.width) * box.height, 0.0);
  for (std::size_t i = 0; i < count; ++i) {
    float xyz[3];
    std::memcpy(xyz, points + i * point_stride, sizeof(xyz));
    const double x = xyz[0];
    const double y = xyz[1];
    const double z = xyz[2];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !(z > kMinDepth) || !(z < kMaxDepth)) {
      continue;
    }
    const double uf = std::floor(fx * x / z + cx) - box.left;
    const double vf = std::floor(fy * y / z + cy) - box.top;
    if (uf < 0.0 || uf >= box.width || vf < 0.0 || vf >= box.height) {
      continue;
    }
    double & cell = crop[static_cast<std::size_t>(vf) * box.width + static_cast<std::size_t>(uf)];
    if (cell == 0.0 || z < cell) {
      cell = z;
    }
  }
  for (int r = 0; r < model_height; ++r) {
    const auto row = static_cast<std::size_t>(std::floor(static_cast<double>(r) * box.height / model_height));
    for (int c = 0; c < model_width; ++c) {
      const auto col = static_cast<std::size_t>(std::floor(static_cast<double>(c) * box.width / model_width));
      const double z = crop[row * box.width + col];
      const std::size_t i = static_cast<std::size_t>(r) * model_width + c;
      out[i] = z > 0.0 ? static_cast<float>(z * (1.0 / static_cast<double>(ray_z[i]))) : 0.0f;
    }
  }
}

}  // namespace wato::perception::map_anything
