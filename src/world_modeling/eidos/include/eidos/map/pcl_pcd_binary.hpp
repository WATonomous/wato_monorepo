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

#include <pcl/point_cloud.h>

#include <cstddef>
#include <cstring>
#include <vector>

#include "eidos/map/format.hpp"
#include "eidos/utils/types.hpp"

namespace eidos::formats
{

/// @brief Format for pcl::PointCloud<PointType>::Ptr: the packed PointType array without a PCD header. A
///        null or empty cloud serializes to no bytes.
class PclPcdBinary : public Format
{
public:
  std::vector<uint8_t> serialize(const std::any & data) override
  {
    auto cloud = std::any_cast<pcl::PointCloud<PointType>::Ptr>(data);
    if (!cloud || cloud->empty()) return {};
    size_t total = cloud->size() * sizeof(PointType);
    std::vector<uint8_t> buf(total);
    std::memcpy(buf.data(), cloud->points.data(), total);
    return buf;
  }

  std::any deserialize(const std::vector<uint8_t> & bytes) override
  {
    if (bytes.empty()) return std::any{};
    size_t num = bytes.size() / sizeof(PointType);
    if (num == 0) return std::any{};
    auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
    cloud->resize(num);
    std::memcpy(cloud->points.data(), bytes.data(), num * sizeof(PointType));
    cloud->width = static_cast<uint32_t>(num);
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
  }

  std::size_t memoryBytes(const std::any & data) const override
  {
    const auto * cloud = std::any_cast<pcl::PointCloud<PointType>::Ptr>(&data);
    if (!cloud || !*cloud) return 0;
    return sizeof(pcl::PointCloud<PointType>) + (*cloud)->points.capacity() * sizeof(PointType);
  }
};

}  // namespace eidos::formats
