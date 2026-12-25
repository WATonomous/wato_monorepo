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

// Reference values come from map_anything/export.py (crop_box, model_intrinsics, lidar_depth) and
// torch.nn.functional.interpolate(mode="bicubic", antialias=True) applied to unit vectors.

#include <cmath>
#include <cstdint>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <catch2/catch_all.hpp>

#include "map_anything/preprocess.hpp"

using Catch::Matchers::WithinAbs;
using wato::perception::map_anything::antialiasBicubicWeights;
using wato::perception::map_anything::CropBox;
using wato::perception::map_anything::cropBox;
using wato::perception::map_anything::lidarDepth;
using wato::perception::map_anything::modelIntrinsics;
using wato::perception::map_anything::rayDirections;

namespace
{

constexpr int kWidth = 518;
constexpr int kHeight = 336;

Eigen::Matrix3d camera()
{
  Eigen::Matrix3d k;
  k << 1000.0, 0.0, 725.3, 0.0, 1010.0, 540.7, 0.0, 0.0, 1.0;
  return k;
}

void requireRow(
  const wato::perception::map_anything::ResampleWeights & w, int row, int start, const std::vector<float> & expected)
{
  REQUIRE(w.start[row] == start);
  for (std::size_t k = 0; k < expected.size(); ++k) {
    REQUIRE_THAT(w.weights[row * w.taps + k], WithinAbs(expected[k], 2e-6));
  }
  for (int k = static_cast<int>(expected.size()); k < w.taps; ++k) {
    REQUIRE(w.weights[row * w.taps + k] == 0.0f);
  }
}

}  // namespace

TEST_CASE("crop box and model intrinsics match export.py", "[preprocess]")
{
  const CropBox box = cropBox(camera(), 1440, 1080, 110, kWidth, kHeight);
  REQUIRE(box == CropBox{63, 111, 1324, 859});
  const Eigen::Matrix3d k = modelIntrinsics(camera(), box, kWidth, kHeight);
  REQUIRE_THAT(k(0, 0), WithinAbs(391.238671, 1e-6));
  REQUIRE_THAT(k(1, 1), WithinAbs(395.064028, 1e-6));
  REQUIRE_THAT(k(0, 2), WithinAbs(259.117372, 1e-6));
  REQUIRE_THAT(k(1, 2), WithinAbs(168.078231, 1e-6));
}

TEST_CASE("a principal point outside the kept image is rejected", "[preprocess]")
{
  Eigen::Matrix3d k = camera();
  k(1, 2) = 1000.0;  // below the rows left after crop_bottom
  REQUIRE_THROWS_AS(cropBox(k, 1440, 1080, 110, kWidth, kHeight), std::invalid_argument);
}

TEST_CASE("downscaling weights match torch antialiased bicubic", "[preprocess]")
{
  const auto w = antialiasBicubicWeights(1324, kWidth);
  requireRow(w, 0, 0, {0.3419627f, 0.4142801f, 0.2499213f, 0.0405507f, -0.0300482f, -0.0166666f});
  requireRow(
    w,
    1,
    0,
    {-0.0284874f, 0.0222563f, 0.2059025f, 0.3716154f, 0.3314346f, 0.1366461f, -0.0076253f, -0.0268819f, -0.0048604f});
  requireRow(
    w,
    100,
    252,
    {-0.0115585f,
     -0.0290023f,
     0.0174306f,
     0.1995981f,
     0.3725644f,
     0.3421574f,
     0.1472653f,
     -0.0049111f,
     -0.027756f,
     -0.0057881f});
  requireRow(w, 517, 1318, {-0.0166686f, -0.0300465f, 0.040563f, 0.2499349f, 0.414277f, 0.3419402f});
  for (int i = 0; i < kWidth; ++i) {
    const float sum = std::accumulate(w.weights.begin() + i * w.taps, w.weights.begin() + (i + 1) * w.taps, 0.0f);
    REQUIRE_THAT(sum, WithinAbs(1.0, 1e-5));
    REQUIRE(w.start[i] >= 0);
  }
}

TEST_CASE("upscaling weights match torch antialiased bicubic", "[preprocess]")
{
  const auto w = antialiasBicubicWeights(300, kWidth);
  requireRow(w, 0, 0, {1.0783019f, -0.0783019f});
  requireRow(w, 259, 148, {-0.0174819f, 0.1798041f, 0.9032717f, -0.0655938f});
}

TEST_CASE("rays are unit vectors through the principal point", "[preprocess]")
{
  const CropBox box = cropBox(camera(), 1440, 1080, 110, kWidth, kHeight);
  const auto rays = rayDirections(modelIntrinsics(camera(), box, kWidth, kHeight), kWidth, kHeight);
  const std::size_t plane = static_cast<std::size_t>(kWidth) * kHeight;
  REQUIRE(rays.size() == 3 * plane);
  const std::size_t centre = 168 * kWidth + 259;  // nearest pixel to (259.1, 168.1)
  REQUIRE_THAT(rays[2 * plane + centre], WithinAbs(1.0, 1e-6));
  const std::size_t corner = 0;
  const double norm = std::sqrt(
    rays[corner] * rays[corner] + rays[plane + corner] * rays[plane + corner] +
    rays[2 * plane + corner] * rays[2 * plane + corner]);
  REQUIRE_THAT(norm, WithinAbs(1.0, 1e-6));
  REQUIRE(rays[corner] < 0.0f);
  REQUIRE(rays[plane + corner] < 0.0f);
}

TEST_CASE("lidar depth matches export.py", "[preprocess]")
{
  const Eigen::Matrix3d k = camera();
  const CropBox box = cropBox(k, 1440, 1080, 110, kWidth, kHeight);
  const auto rays = rayDirections(modelIntrinsics(k, box, kWidth, kHeight), kWidth, kHeight);
  const std::size_t plane = static_cast<std::size_t>(kWidth) * kHeight;
  // x, y, z plus a padding float, as a PointCloud2 with point_step 16
  const std::vector<float> points = {
    0.0f,  0.0f, 10.0f,  0.0f,  // hidden behind the next one
    0.0f,  0.0f, 5.0f,   0.0f,  //
    1.0f,  0.5f, 8.0f,   0.0f,  // its crop pixel is not sampled by the nearest-neighbour resize
    -2.0f, 0.3f, 20.0f,  0.0f,  //
    0.0f,  0.0f, 0.3f,   0.0f,  // too near
    0.0f,  0.0f, 100.0f, 0.0f,  // too far
    50.0f, 0.0f, 1.0f,   0.0f};  // outside the image
  std::vector<float> depth(plane, -1.0f);
  lidarDepth(
    reinterpret_cast<const std::uint8_t *>(points.data()),
    points.size() / 4,
    16,
    k,
    box,
    kWidth,
    kHeight,
    rays.data() + 2 * plane,
    depth.data());
  std::vector<std::size_t> filled;
  for (std::size_t i = 0; i < plane; ++i) {
    if (depth[i] != 0.0f) {
      filled.push_back(i);
    }
  }
  REQUIRE(filled.size() == 2);
  REQUIRE(filled[0] == 168 * kWidth + 259);
  REQUIRE_THAT(depth[filled[0]], WithinAbs(5.0, 1e-5));
  REQUIRE(filled[1] == 174 * kWidth + 220);
  REQUIRE_THAT(depth[filled[1]], WithinAbs(20.10195541381836, 1e-4));
}
