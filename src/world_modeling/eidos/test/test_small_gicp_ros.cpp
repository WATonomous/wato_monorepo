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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "eidos/plugins/factors/liso_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace
{

using Vector6 = Eigen::Matrix<double, 6, 1>;

// ---- Reading a PointCloud2 ----

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

PointField field(const std::string & name, uint32_t offset, uint8_t datatype)
{
  PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  return f;
}

/// Organized cloud of xyz points (float32 or float64), with row_padding bytes after each row.
PointCloud2 makeCloud(const std::vector<std::vector<double>> & rows_x, bool float64 = false, uint32_t row_padding = 0)
{
  PointCloud2 msg;
  const uint8_t type = float64 ? PointField::FLOAT64 : PointField::FLOAT32;
  const uint32_t size = float64 ? 8 : 4;
  msg.fields = {field("x", 0, type), field("y", size, type), field("z", 2 * size, type)};
  msg.point_step = 3 * size + 2;  // 2 bytes of another field
  msg.height = static_cast<uint32_t>(rows_x.size());
  msg.width = static_cast<uint32_t>(rows_x.front().size());
  msg.row_step = msg.width * msg.point_step + row_padding;
  msg.is_bigendian = false;
  msg.data.assign(msg.row_step * msg.height, 0xAB);
  for (size_t r = 0; r < rows_x.size(); ++r) {
    for (size_t c = 0; c < rows_x[r].size(); ++c) {
      uint8_t * p = msg.data.data() + r * msg.row_step + c * msg.point_step;
      const double xyz[3] = {rows_x[r][c], 1.0, 2.0};
      for (int k = 0; k < 3; ++k) {
        if (float64) {
          std::memcpy(p + k * size, &xyz[k], size);
        } else {
          const float v = static_cast<float>(xyz[k]);
          std::memcpy(p + k * size, &v, size);
        }
      }
    }
  }
  return msg;
}

TEST(FromRosMsg, DenseFloat32)
{
  auto cloud = eidos::fromRosMsg(makeCloud({{1.0, 2.0, 3.0}}));
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_DOUBLE_EQ(cloud->point(2).x(), 3.0);
  EXPECT_DOUBLE_EQ(cloud->point(2).y(), 1.0);
  EXPECT_DOUBLE_EQ(cloud->point(2).z(), 2.0);
}

TEST(FromRosMsg, Float64)
{
  auto cloud = eidos::fromRosMsg(makeCloud({{1.25, -7.5}}, true));
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_DOUBLE_EQ(cloud->point(1).x(), -7.5);
  EXPECT_DOUBLE_EQ(cloud->point(1).z(), 2.0);
}

TEST(FromRosMsg, PaddedRowsUseRowStep)
{
  auto cloud = eidos::fromRosMsg(makeCloud({{1.0, 2.0}, {3.0, 4.0}, {5.0, 6.0}}, false, 7));
  ASSERT_EQ(cloud->size(), 6u);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(cloud->point(i).x(), static_cast<double>(i + 1));
    EXPECT_DOUBLE_EQ(cloud->point(i).y(), 1.0);
  }
}

TEST(FromRosMsg, TruncatedDataIsRejected)
{
  auto msg = makeCloud({{1.0, 2.0}, {3.0, 4.0}});
  msg.data.resize(msg.data.size() - 1);
  std::string error;
  auto cloud = eidos::fromRosMsg(msg, {}, &error);
  EXPECT_TRUE(cloud->empty());
  EXPECT_NE(error.find("bytes"), std::string::npos) << error;
}

TEST(FromRosMsg, BadLayoutsAreRejectedWithAReason)
{
  std::string error;
  auto msg = makeCloud({{1.0}});
  msg.is_bigendian = true;
  EXPECT_TRUE(eidos::fromRosMsg(msg, {}, &error)->empty());
  EXPECT_NE(error.find("byte order"), std::string::npos) << error;

  msg = makeCloud({{1.0}});
  msg.fields[1].datatype = PointField::UINT16;
  EXPECT_TRUE(eidos::fromRosMsg(msg, {}, &error)->empty());
  EXPECT_NE(error.find("datatype"), std::string::npos) << error;

  msg = makeCloud({{1.0}});
  msg.fields.pop_back();
  EXPECT_TRUE(eidos::fromRosMsg(msg, {}, &error)->empty());
  EXPECT_NE(error.find("x/y/z"), std::string::npos) << error;

  msg = makeCloud({{1.0, 2.0}});
  msg.row_step = msg.point_step;  // shorter than one row
  EXPECT_TRUE(eidos::fromRosMsg(msg, {}, &error)->empty());
  EXPECT_NE(error.find("row_step"), std::string::npos) << error;

  msg = makeCloud({{1.0}});
  msg.fields[2].offset = msg.point_step - 2;
  EXPECT_TRUE(eidos::fromRosMsg(msg, {}, &error)->empty());
  EXPECT_NE(error.find("point_step"), std::string::npos) << error;
}

TEST(FromRosMsg, DropsNonFiniteZeroAndOutOfRangePoints)
{
  auto msg = makeCloud({{1.0, NAN, 3.0, 50.0}});
  // Make the second-last point an exact (0, 0, 0) "no return"
  uint8_t * p = msg.data.data() + 2 * msg.point_step;
  const float zero = 0.0f;
  for (int k = 0; k < 3; ++k) std::memcpy(p + 4 * k, &zero, 4);

  auto all = eidos::fromRosMsg(msg);
  ASSERT_EQ(all->size(), 2u);  // NaN and zero dropped
  EXPECT_DOUBLE_EQ(all->point(0).x(), 1.0);
  EXPECT_DOUBLE_EQ(all->point(1).x(), 50.0);

  eidos::CloudRangeFilter filter;
  filter.min_range = 3.0;  // drops (1, 1, 2): range 2.45 m
  filter.max_range = 40.0;  // drops (50, 1, 2)
  std::string error;
  auto filtered = eidos::fromRosMsg(msg, filter, &error);
  EXPECT_TRUE(filtered->empty());
  EXPECT_NE(error.find("range"), std::string::npos) << error;

  filter.max_range = 0.0;
  filtered = eidos::fromRosMsg(msg, filter);
  ASSERT_EQ(filtered->size(), 1u);
  EXPECT_DOUBLE_EQ(filtered->point(0).x(), 50.0);
}

/// Dense float32 xyz cloud with one extra per-point time field of the given datatype at offset 12.
PointCloud2 makeTimedCloud(const std::vector<double> & xs, const std::string & name, uint8_t datatype, double scale)
{
  PointCloud2 msg;
  msg.fields = {
    field("x", 0, PointField::FLOAT32),
    field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32),
    field(name, 12, datatype)};
  msg.point_step = 20;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(xs.size());
  msg.row_step = msg.width * msg.point_step;
  msg.is_bigendian = false;
  msg.data.assign(msg.row_step, 0);
  for (size_t i = 0; i < xs.size(); ++i) {
    uint8_t * p = msg.data.data() + i * msg.point_step;
    const float xyz[3] = {static_cast<float>(xs[i]), 1.0f, 2.0f};
    std::memcpy(p, xyz, sizeof(xyz));
    const double t = 0.01 * static_cast<double>(i) * scale;  // 10 ms apart
    if (datatype == PointField::UINT32) {
      const uint32_t v = static_cast<uint32_t>(std::llround(t));
      std::memcpy(p + 12, &v, 4);
    } else if (datatype == PointField::FLOAT32) {
      const float v = static_cast<float>(t);
      std::memcpy(p + 12, &v, 4);
    } else if (datatype == PointField::FLOAT64) {
      std::memcpy(p + 12, &t, 8);
    }
  }
  return msg;
}

TEST(FromRosMsg, ReadsPerPointTimesAlignedWithTheKeptPoints)
{
  // Ouster-style "t": uint32 nanoseconds; the second point is out of range and dropped with its time
  const auto msg = makeTimedCloud({5.0, 200.0, 7.0}, "t", PointField::UINT32, 1e9);
  eidos::CloudRangeFilter filter;
  filter.max_range = 100.0;
  eidos::PointTimes times;
  const auto cloud = eidos::fromRosMsg(msg, filter, nullptr, eidos::PointTimeRequest{}, &times);
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(times.field, "t");
  ASSERT_EQ(times.values.size(), 2u);
  EXPECT_NEAR(times.values[0], 0.0, 1e-12);
  EXPECT_NEAR(times.values[1], 0.02, 1e-12);

  // Velodyne-style "time": float32 seconds; an explicit field name and unit
  const auto velodyne = makeTimedCloud({5.0, 6.0}, "time", PointField::FLOAT32, 1.0);
  eidos::fromRosMsg(velodyne, {}, nullptr, eidos::PointTimeRequest{"time", 0.0}, &times);
  ASSERT_EQ(times.values.size(), 2u);
  EXPECT_NEAR(times.values[1], 0.01, 1e-7);
  eidos::fromRosMsg(velodyne, {}, nullptr, eidos::PointTimeRequest{"time", 1e-3}, &times);  // as if ms
  EXPECT_NEAR(times.values[1], 1e-5, 1e-10);
}

TEST(FromRosMsg, MissingOrUnreadableTimeFieldStillReadsTheCloud)
{
  eidos::PointTimes times;
  const auto plain = makeCloud({{1.0, 2.0}});
  EXPECT_EQ(eidos::fromRosMsg(plain, {}, nullptr, eidos::PointTimeRequest{}, &times)->size(), 2u);
  EXPECT_TRUE(times.values.empty());
  EXPECT_TRUE(times.field.empty());
  EXPECT_TRUE(times.error.empty());

  const auto bytes = makeTimedCloud({1.0, 2.0}, "t", PointField::UINT8, 1.0);
  EXPECT_EQ(eidos::fromRosMsg(bytes, {}, nullptr, eidos::PointTimeRequest{}, &times)->size(), 2u);
  EXPECT_TRUE(times.values.empty());
  EXPECT_NE(times.error.find("datatype"), std::string::npos) << times.error;

  const auto timed = makeTimedCloud({1.0, 2.0}, "t", PointField::UINT32, 1e9);
  eidos::fromRosMsg(timed, {}, nullptr, eidos::PointTimeRequest{""}, &times);  // not requested
  EXPECT_TRUE(times.values.empty());
}

// ---- Scan matching ----

// Exactly the result of a start that is already the optimum counts as converged.
TEST(StuckAtOptimum, OnlyAnUnchangedPoseWithNearlyAllInliersAndNoIteration)
{
  Eigen::Isometry3d start = Eigen::Isometry3d::Identity();
  start.translation().x() = 12.5;
  small_gicp::RegistrationResult r(start);
  r.converged = false;
  r.iterations = 0;
  r.num_inliers = 950;
  EXPECT_TRUE(eidos::stuckAtOptimum(r, start, 1000));
  EXPECT_FALSE(eidos::stuckAtOptimum(r, start, 2000));  // half the scan has no correspondence
  EXPECT_FALSE(eidos::stuckAtOptimum(r, start, 0));
  auto other = r;
  other.iterations = 3;
  EXPECT_FALSE(eidos::stuckAtOptimum(other, start, 1000));
  other = r;
  other.T_target_source.translation().x() += 1e-6;
  EXPECT_FALSE(eidos::stuckAtOptimum(other, start, 1000));
  other = r;
  other.converged = true;  // nothing to correct
  EXPECT_FALSE(eidos::stuckAtOptimum(other, start, 1000));
}

// ---- Keyframe storage ----

TEST(PositionsOnly, DropsFeaturesAndSpareCapacity)
{
  small_gicp::PointCloud cloud;
  cloud.resize(1000);  // points, normals and covariances, like a downsampled scan before shrinking
  cloud.resize(10);
  for (size_t i = 0; i < 10; ++i) cloud.point(i) = Eigen::Vector4d(i, 2.0 * i, -1.0, 1.0);
  auto copy = eidos::positionsOnly(cloud);
  ASSERT_EQ(copy->size(), 10u);
  EXPECT_EQ(copy->points.capacity(), 10u);
  EXPECT_TRUE(copy->normals.empty());
  EXPECT_TRUE(copy->covs.empty());
  EXPECT_TRUE(copy->point(7).isApprox(cloud.point(7)));
}

// ---- Planar (2D-scan) covariances ----

/// 2D corridor at z = 0: walls along x at y = +-1 from x = -10 to 10, optionally an end wall at x = 6.
/// The walls have 0.5 mm of deterministic roughness, so a wall's normal is not as flat as the scan plane.
small_gicp::PointCloud::Ptr corridor(bool end_wall, double shift_x = 0.0)
{
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  for (double x = -10.0; x <= 10.0 + 1e-9; x += 0.02) {
    const double rough = 5e-4 * std::sin(37.0 * x);
    cloud->points.emplace_back(x + shift_x, 1.0 + rough, 0.0, 1.0);
    cloud->points.emplace_back(x + shift_x, -1.0 - rough, 0.0, 1.0);
  }
  if (end_wall) {
    for (double y = -0.98; y <= 0.98 + 1e-9; y += 0.02) {
      cloud->points.emplace_back(6.0 + shift_x + 5e-4 * std::sin(41.0 * y), y, 0.0, 1.0);
    }
  }
  return cloud;
}

TEST(PlanarScan, PlaneRmsSeparatesFlatFrom3dClouds)
{
  EXPECT_LT(eidos::planeRms(*corridor(true)), 1e-6);
  // Tilted copy is still one plane
  auto tilted = corridor(true);
  const Eigen::Matrix3d R = gtsam::Rot3::RzRyRx(0.2, -0.1, 0.5).matrix();
  for (auto & p : tilted->points) p.head<3>() = R * p.head<3>() + Eigen::Vector3d(1, 2, 3);
  EXPECT_LT(eidos::planeRms(*tilted), 1e-6);  // rounding only; the auto threshold is 1 mm
  // The same corridor with 1 m high walls is not
  auto walls = corridor(true);
  for (size_t i = 0, n = walls->size(); i < n; ++i) {
    Eigen::Vector4d p = walls->point(i);
    p.z() = 1.0;
    walls->points.push_back(p);
  }
  EXPECT_GT(eidos::planeRms(*walls), 0.1);
}

TEST(PlanarScan, WallCovarianceIsLooseOnlyAlongTheWall)
{
  // A wall point far from the corridor's ends
  auto wall_point = [](const small_gicp::PointCloud & c) {
    size_t idx = 0;
    for (size_t i = 0; i < c.size(); ++i) {
      if (std::abs(c.point(i).x()) < 0.2 && c.point(i).y() > 0.0) idx = i;
    }
    return idx;
  };
  auto [cloud, tree] = eidos::preprocessPoints(*corridor(false), 0.1, 10, 2, true);
  ASSERT_GT(cloud->size(), 100u);
  // Tight across the wall (y) and the scan plane (z), loose along x
  const Eigen::Matrix3d C = cloud->cov(wall_point(*cloud)).topLeftCorner<3, 3>();
  EXPECT_NEAR(C(0, 0), 1.0, 1e-3);
  EXPECT_NEAR(C(1, 1), 1e-3, 1e-4);
  EXPECT_NEAR(C(2, 2), 1e-3, 1e-4);
  // Default covariances on the same planar cloud: a disc in the scan plane, the same along and across
  auto [plain, plain_tree] = eidos::preprocessPoints(*corridor(false), 0.1, 10, 2, false);
  const Eigen::Matrix3d D = plain->cov(wall_point(*plain)).topLeftCorner<3, 3>();
  EXPECT_NEAR(D(0, 0), D(1, 1), 1e-3);
}

/// Fraction of a 10 cm shift along the corridor that GICP recovers from a zero guess.
double recoveredFraction(bool planar)
{
  auto [target, target_tree] = eidos::preprocessPoints(*corridor(true), 0.1, 10, 2, planar);
  auto [source, source_tree] = eidos::preprocessPoints(*corridor(true, -0.1), 0.1, 10, 2, planar);
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = 0.5;
  setting.max_iterations = 50;
  setting.num_threads = 2;
  const auto result = small_gicp::align(*target, *source, *target_tree, Eigen::Isometry3d::Identity(), setting);
  return result.T_target_source.translation().x() / 0.1;
}

TEST(PlanarScan, LineCovariancesFindTheEndWall)
{
  EXPECT_GT(recoveredFraction(true), 0.9);
  EXPECT_LT(recoveredFraction(true), 1.1);
  // Surface covariances on the flat cloud: point-to-point, pinned by the walls next to the guess
  EXPECT_LT(recoveredFraction(false), 0.5);
}

TEST(PlanarScan, CorridorAxisShowsUpAsDegenerate)
{
  auto [target, target_tree] = eidos::preprocessPoints(*corridor(false), 0.1, 10, 2, true);
  auto [source, source_tree] = eidos::preprocessPoints(*corridor(false), 0.1, 10, 2, true);
  small_gicp::RegistrationSetting setting;
  setting.max_correspondence_distance = 0.5;
  setting.num_threads = 2;
  const auto result = small_gicp::align(*target, *source, *target_tree, Eigen::Isometry3d::Identity(), setting);
  Vector6 base = Vector6::Constant(1e-4);
  const auto info = eidos::liso::analyzeMatch(result.H, result.num_inliers, base, 1.0, 1.0);
  EXPECT_EQ(info.degenerate_axes, 1);
  EXPECT_GT(std::abs(info.min_direction.x()), 0.99);
}

// ---- Motion prior of the scan match (guess.prior_sigma) ----

TEST(MotionPrior, InformationFollowsThePredictedMotion)
{
  const std::vector<double> sigma = {2e-4, 5e-3};
  const std::vector<double> per_motion = {0.02, 0.1};
  // Standing still: the floors
  auto I = eidos::liso::motionPriorInformation(gtsam::Pose3(), true, 0.0, sigma, per_motion, 0.3);
  EXPECT_NEAR(I(0, 0), 1.0 / (2e-4 * 2e-4), 1.0);
  EXPECT_NEAR(I(5, 5), 1.0 / (5e-3 * 5e-3), 1e-6);
  EXPECT_DOUBLE_EQ(I(0, 3), 0.0);
  // 0.3 m and 0.1 rad predicted: sqrt(floor^2 + (share * motion)^2)
  const gtsam::Pose3 motion(gtsam::Rot3::Yaw(0.1), gtsam::Point3(0.3, 0.0, 0.0));
  I = eidos::liso::motionPriorInformation(motion, true, 0.0, sigma, per_motion, 0.3);
  EXPECT_NEAR(1.0 / std::sqrt(I(2, 2)), std::hypot(2e-4, 0.02 * 0.1), 1e-9);
  EXPECT_NEAR(1.0 / std::sqrt(I(3, 3)), std::hypot(5e-3, 0.1 * 0.3), 1e-9);
  // 0.5 s of it not covered by the gyro: the rotation is held 0.15 rad looser
  I = eidos::liso::motionPriorInformation(motion, true, 0.5, sigma, per_motion, 0.3);
  EXPECT_NEAR(1.0 / std::sqrt(I(0, 0)), std::hypot(2e-4, 0.02 * 0.1) + 0.15, 1e-9);
  // No translation prediction (guess assumes standing still): no translation prior, rotation kept
  I = eidos::liso::motionPriorInformation(motion, false, 0.0, sigma, per_motion, 0.3);
  EXPECT_DOUBLE_EQ(I(3, 3), 0.0);
  EXPECT_GT(I(0, 0), 0.0);
  // Off
  EXPECT_TRUE(eidos::liso::motionPriorInformation(motion, true, 0.0, {0.0, 0.0}, per_motion, 0.3).isZero(0.0));
  // Rotation only
  I = eidos::liso::motionPriorInformation(motion, true, 0.0, {1e-3, 0.0}, per_motion, 0.3);
  EXPECT_GT(I(1, 1), 0.0);
  EXPECT_DOUBLE_EQ(I(4, 4), 0.0);
}

small_gicp::RegistrationSetting corridorSetting()
{
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = 0.5;
  setting.max_iterations = 50;
  setting.num_threads = 2;
  return setting;
}

/// The corridor as seen from a body at (x, y) in it (yaw 0): the cloud in the body frame.
small_gicp::PointCloud::Ptr corridorSeenFrom(bool end_wall, double x, double y)
{
  auto cloud = corridor(end_wall, -x);
  for (auto & p : cloud->points) p.y() -= y;
  return cloud;
}

eidos::MotionPriorFactor priorAt(const Eigen::Isometry3d & guess, double sigma_rot, double sigma_trans)
{
  eidos::MotionPriorFactor prior;
  prior.T_prior = guess;
  prior.information.setZero();
  prior.information.topLeftCorner<3, 3>().diagonal().setConstant(1.0 / (sigma_rot * sigma_rot));
  prior.information.bottomRightCorner<3, 3>().diagonal().setConstant(1.0 / (sigma_trans * sigma_trans));
  return prior;
}

TEST(MotionPrior, WithoutInformationItIsSmallGicpAlign)
{
  auto [target, target_tree] = eidos::preprocessPoints(*corridor(true), 0.1, 10, 2, true);
  auto [source, source_tree] = eidos::preprocessPoints(*corridorSeenFrom(true, 0.1, 0.03), 0.1, 10, 2, true);
  const auto setting = corridorSetting();
  const Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
  const auto plain = small_gicp::align(*target, *source, *target_tree, guess, setting);
  const auto with = eidos::alignWithPrior(*target, *source, *target_tree, guess, setting, eidos::MotionPriorFactor());
  EXPECT_EQ(with.converged, plain.converged);
  EXPECT_EQ(with.iterations, plain.iterations);
  EXPECT_EQ(with.num_inliers, plain.num_inliers);
  EXPECT_TRUE(with.T_target_source.matrix().isApprox(plain.T_target_source.matrix(), 1e-9));
  EXPECT_TRUE(with.H.isApprox(plain.H, 1e-9));
}

TEST(MotionPrior, CorridorAxisStaysAtThePredictionAndTheWallsFixTheRest)
{
  // A corridor without an end wall: the scan fixes y and yaw, nothing fixes x. The body is 5 cm left of
  // where the prediction puts it; the prediction says 10 cm along the corridor.
  auto [target, target_tree] = eidos::preprocessPoints(*corridor(false), 0.1, 10, 2, true);
  auto [source, source_tree] = eidos::preprocessPoints(*corridorSeenFrom(false, 0.3, 0.05), 0.1, 10, 2, true);
  const auto setting = corridorSetting();
  Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
  guess.translation() = Eigen::Vector3d(0.10, 0.0, 0.0);
  const auto prior = priorAt(guess, 0.01, 0.02);
  const auto result = eidos::alignWithPrior(*target, *source, *target_tree, guess, setting, prior);
  EXPECT_TRUE(result.converged);
  EXPECT_NEAR(result.T_target_source.translation().x(), 0.10, 0.005);  // the prediction
  EXPECT_NEAR(result.T_target_source.translation().y(), 0.05, 0.005);  // the scan (2.5 sigma from the prior)
  EXPECT_NEAR(Eigen::AngleAxisd(result.T_target_source.linear()).angle(), 0.0, 1e-3);
  // The result's H is the points' own: the corridor axis still shows up as unconstrained
  Vector6 base = Vector6::Constant(1e-4);
  const auto info = eidos::liso::analyzeMatch(result.H, result.num_inliers, base, 1.0, 1.0);
  EXPECT_EQ(info.degenerate_axes, 1);
  EXPECT_GT(std::abs(info.min_direction.x()), 0.99);
  // A second pass that starts elsewhere keeps the prior where the prediction is
  Eigen::Isometry3d elsewhere = guess;
  elsewhere.translation().x() += 0.07;
  const auto again = eidos::alignWithPrior(*target, *source, *target_tree, elsewhere, setting, prior);
  EXPECT_NEAR(again.T_target_source.translation().x(), 0.10, 0.005);
  EXPECT_NEAR(again.T_target_source.translation().y(), 0.05, 0.005);
}

TEST(MotionPrior, AnEndWallOutweighsALoosePriorAndNotATightOne)
{
  // The end wall (about 20 points, ~500 each across it) fixes x; the body is 10 cm ahead of the prediction
  auto [target, target_tree] = eidos::preprocessPoints(*corridor(true), 0.1, 10, 2, true);
  auto [source, source_tree] = eidos::preprocessPoints(*corridorSeenFrom(true, 0.1, 0.0), 0.1, 10, 2, true);
  const auto setting = corridorSetting();
  const Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
  const auto loose = eidos::alignWithPrior(*target, *source, *target_tree, guess, setting, priorAt(guess, 0.01, 0.05));
  EXPECT_GT(loose.T_target_source.translation().x(), 0.09);
  EXPECT_LT(loose.T_target_source.translation().x(), 0.11);
  const auto tight = eidos::alignWithPrior(*target, *source, *target_tree, guess, setting, priorAt(guess, 0.01, 0.002));
  EXPECT_LT(tight.T_target_source.translation().x(), 0.03);
  EXPECT_GT(tight.T_target_source.translation().x(), 0.0);
}

}  // namespace
