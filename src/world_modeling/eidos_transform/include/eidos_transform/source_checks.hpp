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

#include <algorithm>

#include "eidos_transform/eidos_transform_node.hpp"

/// Limits and predicates shared by the source files of EidosTransformNode.

namespace eidos_transform
{

/// Largest measurement latency (s) compensated by carrying a pose forward to now.
constexpr double kMaxLatencyCompensation = 1.0;

/// A tick more than this (s) after the previous one (stalled tick thread, forward seek) is skipped without predicting
/// either EKF and re-initialises the state; shorter steps are predicted over like any tick.
constexpr double kMaxTickStep = 1.0;

/// twist_interval_mean: longest message interval (s) whose twist is compared with the EKF's velocity at its middle;
/// twists over longer ones are fused as they are.
constexpr double kMaxTwistInterval = 1.0;

/// Seconds of local-EKF velocity kept: half the longest interval plus the largest latency, with a margin.
constexpr double kTwistVelocityHistory = 0.5 * kMaxTwistInterval + kMaxLatencyCompensation + 0.5;

/// True if the source fuses a linear velocity (odometry twist).
inline bool observesLinearTwist(const MeasurementSource & src)
{
  return src.type != "imu" && (src.twist_mask[3] || src.twist_mask[4] || src.twist_mask[5]);
}

/// True if fusing a measurement of this source constrains the linear motion of an EKF.
/// motion_only: its pose is skipped or cannot correct the velocity. twist: it carries a twist.
inline bool observesLinearMotion(const MeasurementSource & src, bool motion_only, bool twist = true)
{
  if (src.type == "imu") return false;  // accelerometer integration is dead reckoning, not an observation
  const bool pose = !motion_only && (src.pose_mask[3] || src.pose_mask[4] || src.pose_mask[5]);
  return pose || (twist && observesLinearTwist(src));
}

/// The same for the angular motion.
inline bool observesAngularMotion(const MeasurementSource & src, bool motion_only, bool twist = true)
{
  if (src.type == "imu") {
    return src.use_angular_velocity || (src.use_orientation && src.use_absolute_yaw && !motion_only);
  }
  const bool pose = !motion_only && (src.pose_mask[0] || src.pose_mask[1] || src.pose_mask[2]);
  return pose || (twist && (src.twist_mask[0] || src.twist_mask[1] || src.twist_mask[2]));
}

/// True if the source fuses an absolute pose (odometry pose DOFs or IMU orientation).
inline bool fusesPose(const MeasurementSource & src)
{
  if (src.type == "imu") return src.use_orientation;
  return std::any_of(src.pose_mask.begin(), src.pose_mask.end(), [](bool b) { return b; });
}

}  // namespace eidos_transform
