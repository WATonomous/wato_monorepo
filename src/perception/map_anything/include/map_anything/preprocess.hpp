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
#include <vector>

#include "map_anything/image_kernels.hpp"

/// Everything that turns a camera image (and lidar points) into the model's inputs. Each function
/// mirrors one in map_anything/export.py, which the exported engines were checked against.
namespace wato::perception::map_anything
{

/// The largest box of the model's aspect ratio centred on the principal point (MapAnything's poses
/// assume a centred principal point) that leaves out the bottom crop_bottom rows. Rounds half to
/// even, as Python's round(). Throws std::invalid_argument if the principal point leaves no image.
CropBox cropBox(
  const Eigen::Matrix3d & intrinsics,
  int image_width,
  int image_height,
  int crop_bottom,
  int model_width,
  int model_height);

/// Intrinsics of the model input made from box of an image with intrinsics.
Eigen::Matrix3d modelIntrinsics(
  const Eigen::Matrix3d & intrinsics, const CropBox & box, int model_width, int model_height);

/// One dimension of an antialiased bicubic resize (PyTorch interpolate(mode="bicubic",
/// antialias=True, align_corners=False), the PIL filter with a = -0.5): output sample i is
/// sum_k weights[i * taps + k] * input[start[i] + k]. Rows are zero-padded to taps.
struct ResampleWeights
{
  int taps = 0;
  std::vector<int> start;
  std::vector<float> weights;
};

ResampleWeights antialiasBicubicWeights(int input_size, int output_size);

/// (3, H, W) unit ray directions of a pinhole camera, pixel (u, v) at integer coordinates (no
/// half-pixel offset), computed in float32 as upstream does.
std::vector<float> rayDirections(const Eigen::Matrix3d & model_intrinsics, int model_width, int model_height);

/// Lidar depth range used by the model input (as map_anything/depth.py).
constexpr double kMinDepth = 0.5;
constexpr double kMaxDepth = 80.0;

/// (H, W) depth along each model pixel's ray, 0 where unknown, from points in the camera's optical
/// frame at the image's time: projected into the crop box at its own resolution (nearest point
/// wins), resampled to the model's size by nearest neighbour, z turned into distance along the
/// ray. ray_z is the third plane of rayDirections() for the model intrinsics of this box.
/// points: count x, y, z float32 triples, point_stride bytes apart.
void lidarDepth(
  const std::uint8_t * points,
  std::size_t count,
  std::size_t point_stride,
  const Eigen::Matrix3d & intrinsics,
  const CropBox & box,
  int model_width,
  int model_height,
  const float * ray_z,
  float * out);

}  // namespace wato::perception::map_anything
