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
#include <cstring>
#include <memory>
#include <vector>

#include <small_gicp/points/point_cloud.hpp>

#include "eidos/map/format.hpp"

namespace eidos::formats
{

/**
 * @brief Format for small_gicp::PointCloud::Ptr: a uint64 point count, then the points as packed
 *        Eigen::Vector4d, 32 bytes per point.
 *
 * Only the points are stored. A consumer that needs normals or covariances recomputes them, for example
 * with small_gicp::preprocess_points. A null or empty cloud serializes to no bytes.
 */
class SmallGicpBinary : public Format
{
public:
  std::vector<uint8_t> serialize(const std::any & data) override
  {
    auto cloud = std::any_cast<small_gicp::PointCloud::Ptr>(data);
    if (!cloud || cloud->empty()) return {};
    size_t n = cloud->size();
    std::vector<uint8_t> buf(sizeof(uint64_t) + n * 4 * sizeof(double));
    uint64_t num = n;
    std::memcpy(buf.data(), &num, sizeof(uint64_t));
    for (size_t i = 0; i < n; i++) {
      const auto & pt = cloud->point(i);
      double vals[4] = {pt.x(), pt.y(), pt.z(), pt.w()};
      std::memcpy(buf.data() + sizeof(uint64_t) + i * 4 * sizeof(double), vals, 4 * sizeof(double));
    }
    return buf;
  }

  std::any deserialize(const std::vector<uint8_t> & bytes) override
  {
    if (bytes.size() < sizeof(uint64_t)) return std::any{};
    uint64_t num;
    std::memcpy(&num, bytes.data(), sizeof(uint64_t));
    if (bytes.size() < sizeof(uint64_t) + num * 4 * sizeof(double)) return std::any{};

    auto cloud = std::make_shared<small_gicp::PointCloud>();
    // Not PointCloud::resize(), which would also allocate normals and covariances (160 B per point).
    cloud->points.resize(num);
    for (uint64_t i = 0; i < num; i++) {
      double vals[4];
      std::memcpy(vals, bytes.data() + sizeof(uint64_t) + i * 4 * sizeof(double), 4 * sizeof(double));
      cloud->point(i) = Eigen::Vector4d(vals[0], vals[1], vals[2], vals[3]);
    }
    return cloud;
  }

  std::size_t memoryBytes(const std::any & data) const override
  {
    const auto * cloud = std::any_cast<small_gicp::PointCloud::Ptr>(&data);
    if (!cloud || !*cloud) return 0;
    const auto & c = **cloud;
    return sizeof(c) + c.points.capacity() * sizeof(Eigen::Vector4d) + c.normals.capacity() * sizeof(Eigen::Vector4d) +
           c.covs.capacity() * sizeof(Eigen::Matrix4d);
  }
};

}  // namespace eidos::formats
