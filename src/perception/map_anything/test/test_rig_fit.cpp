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

#include <cmath>
#include <stdexcept>
#include <vector>

#include <catch2/catch_all.hpp>

#include "map_anything/rig_fit.hpp"

using Catch::Matchers::WithinAbs;
using wato::perception::map_anything::averagePoses;
using wato::perception::map_anything::meanRotation;
using wato::perception::map_anything::Poses;
using wato::perception::map_anything::relativeRigPose;
using wato::perception::map_anything::relativeRigPosePerCamera;
using wato::perception::map_anything::rigPose;
using wato::perception::map_anything::rotationAngle;

namespace
{

Eigen::Isometry3d pose(double roll, double pitch, double yaw, double x, double y, double z)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
  out.translation() = Eigen::Vector3d(x, y, z);
  return out;
}

bool near(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double tol = 1e-9)
{
  return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff() < tol;
}

// A rig of four cameras looking out in four directions, as the pano cameras do.
Poses rig()
{
  return {
    pose(-M_PI / 2, 0, -M_PI / 2, 0.2, 0.0, 1.5),
    pose(-M_PI / 2, 0, 0.0, 0.0, 0.2, 1.5),
    pose(-M_PI / 2, 0, M_PI / 2, -0.2, 0.0, 1.5),
    pose(-M_PI / 2, 0, M_PI, 0.0, -0.2, 1.5)};
}

}  // namespace

TEST_CASE("mean rotation of rotations about one axis is the middle one", "[rig_fit]")
{
  const std::vector<Eigen::Matrix3d> rotations = {
    pose(0, 0, 0.1, 0, 0, 0).rotation(), pose(0, 0, 0.2, 0, 0, 0).rotation(), pose(0, 0, 0.3, 0, 0, 0).rotation()};
  REQUIRE_THAT(rotationAngle(meanRotation(rotations).transpose() * rotations[1]), WithinAbs(0.0, 1e-9));
}

TEST_CASE("mean rotation ignores the quaternion sign", "[rig_fit]")
{
  const Eigen::Matrix3d r = pose(0.3, -0.2, 2.9, 0, 0, 0).rotation();
  // same rotation, opposite quaternion signs
  const Eigen::Quaterniond q(r);
  const Eigen::Quaterniond flipped(-q.w(), -q.x(), -q.y(), -q.z());
  REQUIRE_THAT(
    rotationAngle(meanRotation({q.toRotationMatrix(), flipped.toRotationMatrix()}).transpose() * r),
    WithinAbs(0.0, 1e-9));
}

TEST_CASE("average takes the per-axis median translation (numpy median for even counts)", "[rig_fit]")
{
  const Poses estimates = {
    pose(0, 0, 0, 0, 0, 0), pose(0, 0, 0, 1, 10, 0), pose(0, 0, 0, 2, 20, 0), pose(0, 0, 0, 100, 30, 0)};
  const auto mean = averagePoses(estimates);
  REQUIRE_THAT(mean.world_from_rig.translation().x(), WithinAbs(1.5, 1e-12));
  REQUIRE_THAT(mean.world_from_rig.translation().y(), WithinAbs(15.0, 1e-12));
  REQUIRE(mean.cameras == 4);
  // RMS distance from (1.5, 15, 0)
  const double expected =
    std::sqrt((std::pow(1.5, 2) + 225 + std::pow(0.5, 2) + 25 + std::pow(0.5, 2) + 25 + std::pow(98.5, 2) + 225) / 4.0);
  REQUIRE_THAT(mean.trans_spread, WithinAbs(expected, 1e-9));
  REQUIRE_THAT(mean.rot_spread, WithinAbs(0.0, 1e-9));
}

TEST_CASE("exact camera poses give the rig motion with no spread", "[rig_fit]")
{
  const Poses extrinsics = rig();
  const Eigen::Isometry3d world_from_rig_a = pose(0.01, -0.02, 0.4, 3.0, -1.0, 0.2);
  const Eigen::Isometry3d motion = pose(0.0, 0.01, 0.05, 4.8, 0.3, 0.0);
  const Eigen::Isometry3d world_from_rig_b = world_from_rig_a * motion;
  Poses a;
  Poses b;
  for (const auto & extrinsic : extrinsics) {
    a.push_back(world_from_rig_a * extrinsic);
    b.push_back(world_from_rig_b * extrinsic);
  }

  const auto joint = relativeRigPose(a, extrinsics, b, extrinsics);
  REQUIRE(near(joint.rig_a_from_rig_b, motion));
  REQUIRE_THAT(joint.trans_spread, WithinAbs(0.0, 1e-9));
  REQUIRE_THAT(joint.rot_spread, WithinAbs(0.0, 1e-6));
  REQUIRE(joint.cameras == 4);

  const auto per_camera = relativeRigPosePerCamera(a, b, extrinsics);
  REQUIRE(near(per_camera.rig_a_from_rig_b, motion));
  REQUIRE(per_camera.cameras == 4);

  REQUIRE(near(rigPose(a, extrinsics).world_from_rig, world_from_rig_a));
}

TEST_CASE("joint fit combines the spreads of both instants", "[rig_fit]")
{
  const Poses extrinsics = {pose(0, 0, 0, 0, 0, 0), pose(0, 0, 0, 0, 0, 0)};
  const Poses a = {pose(0, 0, 0, -0.1, 0, 0), pose(0, 0, 0, 0.1, 0, 0)};  // spread 0.1
  const Poses b = {pose(0, 0, 0, 5, -0.2, 0), pose(0, 0, 0, 5, 0.2, 0)};  // spread 0.2
  const auto joint = relativeRigPose(a, extrinsics, b, extrinsics);
  REQUIRE_THAT(joint.trans_spread, WithinAbs(std::hypot(0.1, 0.2), 1e-12));
  REQUIRE_THAT(joint.rig_a_from_rig_b.translation().x(), WithinAbs(5.0, 1e-12));
}

TEST_CASE("mismatched inputs are rejected", "[rig_fit]")
{
  REQUIRE_THROWS_AS(rigPose({}, {}), std::invalid_argument);
  REQUIRE_THROWS_AS(rigPose(rig(), {rig()[0]}), std::invalid_argument);
  REQUIRE_THROWS_AS(relativeRigPosePerCamera(rig(), {rig()[0]}, rig()), std::invalid_argument);
}
