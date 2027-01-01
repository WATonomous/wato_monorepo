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
#include <Eigen/Geometry>
#include <vector>

/// Rig poses from per-camera poses (C++ port of map_anything/rig.py).
///
/// The model predicts one pose per camera image, all in one arbitrary world frame. Every camera is
/// rigidly mounted, so each predicted camera pose is also an estimate of the rig pose. The
/// estimates are averaged (mean rotation, median translation) and their disagreement is reported
/// as a quality measure.
namespace wato::perception::map_anything
{

using Poses = std::vector<Eigen::Isometry3d>;

/// Rig pose averaged over its cameras, with the disagreement between the cameras.
struct RigPose
{
  Eigen::Isometry3d world_from_rig = Eigen::Isometry3d::Identity();
  double trans_spread = 0.0;  ///< m, RMS distance of the per-camera estimates from the average
  double rot_spread = 0.0;  ///< rad, RMS angle of the per-camera estimates from the average
  std::size_t cameras = 0;
};

/// Motion of the rig between two instants: rig_a_from_rig_b = T_rig_a^-1 * T_rig_b.
struct RelativeRigPose
{
  Eigen::Isometry3d rig_a_from_rig_b = Eigen::Isometry3d::Identity();
  double trans_spread = 0.0;  ///< m
  double rot_spread = 0.0;  ///< rad
  std::size_t cameras = 0;
};

/// Angle (rad) of a rotation matrix.
double rotationAngle(const Eigen::Matrix3d & rotation);

/// Chordal L2 mean of rotations (the quaternion that maximizes sum (q_i . q)^2), as
/// scipy.spatial.transform.Rotation.mean.
Eigen::Matrix3d meanRotation(const std::vector<Eigen::Matrix3d> & rotations);

/// Mean rotation, per-axis median translation, and the RMS spreads around them.
RigPose averagePoses(const Poses & estimates);

/// Rig pose of one instant from its cameras' predicted poses and extrinsics.
/// Throws std::invalid_argument on empty or mismatched inputs.
RigPose rigPose(const Poses & world_from_cameras, const Poses & rig_from_cameras);

/// Rig motion between a and b: the rig pose of each instant averaged, then differenced. Needs the
/// cameras of one instant to be placed correctly relative to each other (overlap or surround).
RelativeRigPose relativeRigPose(
  const Poses & world_from_cameras_a,
  const Poses & rig_from_cameras_a,
  const Poses & world_from_cameras_b,
  const Poses & rig_from_cameras_b);

/// Rig motion between a and b as the average of every camera's own motion, conjugated with its
/// extrinsic. Camera i is the same physical camera at both instants.
RelativeRigPose relativeRigPosePerCamera(
  const Poses & world_from_cameras_a, const Poses & world_from_cameras_b, const Poses & rig_from_cameras);

}  // namespace wato::perception::map_anything
