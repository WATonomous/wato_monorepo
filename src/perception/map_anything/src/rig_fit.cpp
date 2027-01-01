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

#include "map_anything/rig_fit.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/Eigenvalues>
#include <stdexcept>
#include <vector>

namespace wato::perception::map_anything
{

namespace
{

/// numpy.median: the mean of the two middle values for an even count.
double median(std::vector<double> values)
{
  const std::size_t n = values.size();
  std::sort(values.begin(), values.end());
  return n % 2 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

}  // namespace

double rotationAngle(const Eigen::Matrix3d & rotation)
{
  return std::acos(std::clamp((rotation.trace() - 1.0) / 2.0, -1.0, 1.0));
}

Eigen::Matrix3d meanRotation(const std::vector<Eigen::Matrix3d> & rotations)
{
  Eigen::Matrix4d accumulated = Eigen::Matrix4d::Zero();
  for (const auto & rotation : rotations) {
    const Eigen::Vector4d q = Eigen::Quaterniond(rotation).normalized().coeffs();
    accumulated += q * q.transpose();
  }
  // Eigenvalues come in increasing order: the last eigenvector maximizes sum (q_i . q)^2.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(accumulated);
  const Eigen::Vector4d best = solver.eigenvectors().col(3);
  return Eigen::Quaterniond(best[3], best[0], best[1], best[2]).normalized().toRotationMatrix();
}

RigPose averagePoses(const Poses & estimates)
{
  if (estimates.empty()) {
    throw std::invalid_argument("no pose estimates to average");
  }
  std::vector<Eigen::Matrix3d> rotations;
  std::vector<double> axes[3];
  for (const auto & estimate : estimates) {
    rotations.push_back(estimate.rotation());
    for (int k = 0; k < 3; ++k) {
      axes[k].push_back(estimate.translation()[k]);
    }
  }
  RigPose out;
  out.world_from_rig.linear() = meanRotation(rotations);
  out.world_from_rig.translation() = Eigen::Vector3d(median(axes[0]), median(axes[1]), median(axes[2]));
  double trans = 0.0;
  double rot = 0.0;
  for (const auto & estimate : estimates) {
    trans += (estimate.translation() - out.world_from_rig.translation()).squaredNorm();
    rot += std::pow(rotationAngle(out.world_from_rig.rotation().transpose() * estimate.rotation()), 2);
  }
  const double n = static_cast<double>(estimates.size());
  out.trans_spread = std::sqrt(trans / n);
  out.rot_spread = std::sqrt(rot / n);
  out.cameras = estimates.size();
  return out;
}

RigPose rigPose(const Poses & world_from_cameras, const Poses & rig_from_cameras)
{
  if (world_from_cameras.size() != rig_from_cameras.size() || world_from_cameras.empty()) {
    throw std::invalid_argument("need one extrinsic per camera pose, and at least one camera");
  }
  Poses estimates;
  for (std::size_t i = 0; i < world_from_cameras.size(); ++i) {
    estimates.push_back(world_from_cameras[i] * rig_from_cameras[i].inverse());
  }
  return averagePoses(estimates);
}

RelativeRigPose relativeRigPose(
  const Poses & world_from_cameras_a,
  const Poses & rig_from_cameras_a,
  const Poses & world_from_cameras_b,
  const Poses & rig_from_cameras_b)
{
  const RigPose a = rigPose(world_from_cameras_a, rig_from_cameras_a);
  const RigPose b = rigPose(world_from_cameras_b, rig_from_cameras_b);
  RelativeRigPose out;
  out.rig_a_from_rig_b = a.world_from_rig.inverse() * b.world_from_rig;
  out.trans_spread = std::hypot(a.trans_spread, b.trans_spread);
  out.rot_spread = std::hypot(a.rot_spread, b.rot_spread);
  out.cameras = std::min(a.cameras, b.cameras);
  return out;
}

RelativeRigPose relativeRigPosePerCamera(
  const Poses & world_from_cameras_a, const Poses & world_from_cameras_b, const Poses & rig_from_cameras)
{
  if (
    world_from_cameras_a.size() != world_from_cameras_b.size() ||
    world_from_cameras_a.size() != rig_from_cameras.size() || rig_from_cameras.empty())
  {
    throw std::invalid_argument("need the same cameras at both instants, and at least one");
  }
  Poses estimates;
  for (std::size_t i = 0; i < rig_from_cameras.size(); ++i) {
    estimates.push_back(
      rig_from_cameras[i] * world_from_cameras_a[i].inverse() * world_from_cameras_b[i] *
      rig_from_cameras[i].inverse());
  }
  const RigPose mean = averagePoses(estimates);
  RelativeRigPose out;
  out.rig_a_from_rig_b = mean.world_from_rig;
  out.trans_spread = mean.trans_spread;
  out.rot_spread = mean.rot_spread;
  out.cameras = mean.cameras;
  return out;
}

}  // namespace wato::perception::map_anything
