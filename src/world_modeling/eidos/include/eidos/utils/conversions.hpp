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

#include <gtsam/geometry/Pose3.h>
#include <pcl/common/transforms.h>

#include <Eigen/Geometry>

#include "eidos/utils/types.hpp"

namespace eidos
{

/// @brief PoseType of pose, stamped with time in s. The angles are GTSAM's roll, pitch and yaw.
inline PoseType gtsamPose3ToPoseType(const gtsam::Pose3 & pose, double time = 0.0)
{
  PoseType p;
  p.x = static_cast<float>(pose.translation().x());
  p.y = static_cast<float>(pose.translation().y());
  p.z = static_cast<float>(pose.translation().z());
  p.roll = static_cast<float>(pose.rotation().roll());
  p.pitch = static_cast<float>(pose.rotation().pitch());
  p.yaw = static_cast<float>(pose.rotation().yaw());
  p.time = time;
  p.intensity = 0;
  return p;
}

inline Eigen::Affine3f poseTypeToAffine3f(const PoseType & p)
{
  return pcl::getTransformation(p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
}

}  // namespace eidos
