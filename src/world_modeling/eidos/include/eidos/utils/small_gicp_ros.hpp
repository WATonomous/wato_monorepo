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
#include <cmath>
#include <cstdint>
#include <cstring>
#include <Eigen/Eigenvalues>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/lie.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace eidos
{

/// @brief Range limits applied by fromRosMsg(), measured from the cloud's own frame origin.
struct CloudRangeFilter
{
  double min_range = 0.0;  ///< drop points closer than this (m); 0 keeps all
  double max_range = 0.0;  ///< drop points farther than this (m); 0 keeps all
};

/// @brief Which per-point time field fromRosMsg() should read (for motion compensation).
struct PointTimeRequest
{
  /// Field name; "auto" takes the first of t, time, timestamp, offset_time that exists; empty reads none.
  std::string field = "auto";
  /// Seconds per unit of the field; 0: by datatype (integer fields nanoseconds, float fields seconds).
  double unit = 0.0;
};

/// @brief Per-point times read by fromRosMsg().
struct PointTimes
{
  std::vector<double> values;  ///< one per point of the returned cloud, in seconds, as stored (offset or absolute)
  std::string field;  ///< the field read; empty if none (none requested or found, or unreadable)
  std::string error;  ///< why a field that exists could not be read
};

namespace detail
{

/// @brief Time field to read for @p request; nullptr if none. Sets @p error for an unusable field.
inline const sensor_msgs::msg::PointField * findTimeField(
  const sensor_msgs::msg::PointCloud2 & msg, const PointTimeRequest & request, std::string & error)
{
  using sensor_msgs::msg::PointField;
  if (request.field.empty()) return nullptr;
  auto find = [&](const std::string & name) -> const PointField * {
    for (const auto & field : msg.fields) {
      if (field.name == name) return &field;
    }
    return nullptr;
  };
  const PointField * field = nullptr;
  if (request.field == "auto") {
    for (const char * name : {"t", "time", "timestamp", "offset_time"}) {
      if ((field = find(name))) break;
    }
  } else {
    field = find(request.field);
  }
  if (!field) return nullptr;
  std::size_t size = 0;
  switch (field->datatype) {
    case PointField::INT32:
    case PointField::UINT32:
    case PointField::FLOAT32:
      size = 4;
      break;
    case PointField::FLOAT64:
      size = 8;
      break;
    default:
      error = "time field '" + field->name + "' has datatype " + std::to_string(field->datatype) +
              " (only INT32/UINT32/FLOAT32/FLOAT64)";
      return nullptr;
  }
  if (field->count > 1 || field->offset + size > msg.point_step) {
    error = "time field '" + field->name + "' does not fit in point_step " + std::to_string(msg.point_step);
    return nullptr;
  }
  return field;
}

/// @brief Value of a time field in seconds.
inline double readTime(const uint8_t * ptr, const sensor_msgs::msg::PointField & field, double unit)
{
  using sensor_msgs::msg::PointField;
  switch (field.datatype) {
    case PointField::INT32: {
      int32_t v;
      std::memcpy(&v, ptr + field.offset, sizeof(v));
      return v * (unit > 0.0 ? unit : 1e-9);
    }
    case PointField::UINT32: {
      uint32_t v;
      std::memcpy(&v, ptr + field.offset, sizeof(v));
      return v * (unit > 0.0 ? unit : 1e-9);
    }
    case PointField::FLOAT32: {
      float v;
      std::memcpy(&v, ptr + field.offset, sizeof(v));
      return v * (unit > 0.0 ? unit : 1.0);
    }
    default: {
      double v;
      std::memcpy(&v, ptr + field.offset, sizeof(v));
      return v * (unit > 0.0 ? unit : 1.0);
    }
  }
}

}  // namespace detail

/**
 * @brief Convert a ROS PointCloud2 message to a small_gicp::PointCloud.
 *
 * Reads x/y/z stored as FLOAT32 or FLOAT64 in the host byte order, with rows addressed through row_step. A cloud
 * whose fields, byte order or buffer size do not fit is rejected as a whole instead of being misread.
 *
 * Skips NaN/Inf points, exact (0, 0, 0) points (the "no return" placeholder of several drivers) and points outside @p
 * filter.
 *
 * @param msg The sensor_msgs::msg::PointCloud2 to convert.
 * @param filter Range limits, in the cloud's frame.
 * @param error If not null, set to the reason when the result is empty (unchanged otherwise).
 * @param time_request Per-point time field to read into @p times.
 * @param times If not null, receives one time per returned point. Without a readable time field times->values stays
 *        empty (times->error says why for an unreadable one) and the cloud is read anyway.
 * @return The converted cloud, empty if the message is unusable.
 * @note Points are stored as Eigen::Vector4d with w=1.0. Normals and
 *       covariances are not computed; call small_gicp::preprocess_points
 *       if needed.
 */
inline small_gicp::PointCloud::Ptr fromRosMsg(
  const sensor_msgs::msg::PointCloud2 & msg,
  const CloudRangeFilter & filter,
  std::string * error,
  const PointTimeRequest & time_request,
  PointTimes * times)
{
  using sensor_msgs::msg::PointField;
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  if (times) *times = PointTimes();
  auto fail = [&](const std::string & reason) {
    if (error) *error = reason;
    return cloud;
  };

  const PointField * fields[3] = {nullptr, nullptr, nullptr};
  for (const auto & field : msg.fields) {
    if (field.name == "x")
      fields[0] = &field;
    else if (field.name == "y")
      fields[1] = &field;
    else if (field.name == "z")
      fields[2] = &field;
  }
  if (!fields[0] || !fields[1] || !fields[2]) {
    return fail("no x/y/z fields");
  }

  const uint64_t point_step = msg.point_step;
  for (const PointField * f : fields) {
    if (f->datatype != PointField::FLOAT32 && f->datatype != PointField::FLOAT64) {
      return fail("field '" + f->name + "' has datatype " + std::to_string(f->datatype) + " (only FLOAT32/FLOAT64)");
    }
    if (f->count > 1) {
      return fail("field '" + f->name + "' has count " + std::to_string(f->count) + " (expected 1)");
    }
    const uint64_t size = f->datatype == PointField::FLOAT32 ? sizeof(float) : sizeof(double);
    if (f->offset + size > point_step) {
      return fail("field '" + f->name + "' does not fit in point_step " + std::to_string(point_step));
    }
  }

  const uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&one) == 0;
  if (msg.is_bigendian != host_big_endian) {
    return fail("byte order differs from the host's");
  }

  const uint64_t width = msg.width;
  const uint64_t height = msg.height;
  const uint64_t row_step = msg.row_step;
  if (width == 0 || height == 0) {
    return fail("cloud is empty (width x height = 0)");
  }
  if (row_step < width * point_step) {
    return fail("row_step " + std::to_string(row_step) + " < width x point_step " + std::to_string(width * point_step));
  }
  // The last row only needs width x point_step bytes, not the full row_step
  const uint64_t needed = (height - 1) * row_step + width * point_step;
  if (msg.data.size() < needed) {
    return fail("data has " + std::to_string(msg.data.size()) + " bytes, layout needs " + std::to_string(needed));
  }

  auto read = [](const uint8_t * ptr, const PointField * f) -> double {
    if (f->datatype == PointField::FLOAT32) {
      float v;
      std::memcpy(&v, ptr + f->offset, sizeof(float));
      return static_cast<double>(v);
    }
    double v;
    std::memcpy(&v, ptr + f->offset, sizeof(double));
    return v;
  };

  const PointField * time_field = nullptr;
  if (times) {
    time_field = detail::findTimeField(msg, time_request, times->error);
    if (time_field) {
      times->field = time_field->name;
      times->values.reserve(width * height);
    }
  }

  const double min_sq = filter.min_range > 0.0 ? filter.min_range * filter.min_range : 0.0;
  const double max_sq = filter.max_range > 0.0 ? filter.max_range * filter.max_range : 0.0;
  cloud->points.reserve(width * height);
  for (uint64_t row = 0; row < height; ++row) {
    const uint8_t * row_ptr = msg.data.data() + row * row_step;
    for (uint64_t col = 0; col < width; ++col) {
      const uint8_t * ptr = row_ptr + col * point_step;
      const double x = read(ptr, fields[0]);
      const double y = read(ptr, fields[1]);
      const double z = read(ptr, fields[2]);

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (x == 0.0 && y == 0.0 && z == 0.0) {
        continue;  // "no return" placeholder
      }
      const double sq = x * x + y * y + z * z;
      if (sq < min_sq || (max_sq > 0.0 && sq > max_sq)) {
        continue;
      }

      cloud->points.emplace_back(x, y, z, 1.0);
      if (time_field) times->values.push_back(detail::readTime(ptr, *time_field, time_request.unit));
    }
  }

  if (cloud->empty()) {
    if (times) times->values.clear();
    return fail("no finite, non-zero points within the range limits");
  }
  return cloud;
}

/// @brief fromRosMsg() without per-point times.
inline small_gicp::PointCloud::Ptr fromRosMsg(
  const sensor_msgs::msg::PointCloud2 & msg, const CloudRangeFilter & filter = {}, std::string * error = nullptr)
{
  return fromRosMsg(msg, filter, error, PointTimeRequest{""}, nullptr);
}

/**
 * @brief RMS distance of a cloud's points from their best-fitting plane; infinity for fewer than 3 points.
 *
 * About 0 for a 2D laser scan turned into a cloud, at least centimetres for any 3D sensor.
 */
inline double planeRms(const small_gicp::PointCloud & cloud)
{
  const std::size_t n = cloud.size();
  if (n < 3) return std::numeric_limits<double>::infinity();
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < n; ++i) mean += cloud.point(i).head<3>();
  mean /= static_cast<double>(n);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d d = cloud.point(i).head<3>() - mean;
    cov += d * d.transpose();
  }
  cov /= static_cast<double>(n);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov, Eigen::EigenvaluesOnly);
  return std::sqrt(std::max(0.0, eig.eigenvalues()(0)));
}

/**
 * @brief small_gicp covariance setter for a planar cloud (a 2D scan).
 *
 * In a planar cloud the smallest-variance direction of every neighbourhood is the scan-plane normal, so small_gicp's
 * default (1e-3, 1, 1) gives every point the same disc in the scan plane: GICP turns into point-to-point ICP there,
 * sticks to its guess along walls, and its Hessian hides a corridor. Here the plane normal and the wall normal get
 * 1e-3 and only the line direction gets 1: point-to-line in the plane.
 */
template <typename PointCloud>
struct PlanarCovarianceSetter
{
  static void set_invalid(PointCloud & cloud, size_t i)
  {
    small_gicp::CovarianceSetter<PointCloud>::set_invalid(cloud, i);
  }

  static void set(PointCloud & cloud, size_t i, const Eigen::Matrix3d & eigenvectors)
  {
    const Eigen::Vector3d values(1e-3, 1e-3, 1.0);
    Eigen::Matrix4d cov = Eigen::Matrix4d::Zero();
    cov.block<3, 3>(0, 0) = eigenvectors * values.asDiagonal() * eigenvectors.transpose();
    small_gicp::traits::set_cov(cloud, i, cov);
  }
};

/**
 * @brief small_gicp::preprocess_points (voxel downsampling, KD-tree, normals and covariances), with
 *        the covariances of PlanarCovarianceSetter when @p planar.
 */
inline std::pair<small_gicp::PointCloud::Ptr, std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>>>
preprocessPoints(
  const small_gicp::PointCloud & points,
  double downsampling_resolution,
  int num_neighbors,
  int num_threads,
  bool planar)
{
  auto result = small_gicp::preprocess_points(points, downsampling_resolution, num_neighbors, num_threads);
  if (planar && !result.first->empty()) {
    small_gicp::estimate_local_features_omp<PlanarCovarianceSetter<small_gicp::PointCloud>>(
      *result.first, *result.second, num_neighbors, num_threads);
  }
  return result;
}

/**
 * @brief Gaussian prior on a registration result around a predicted pose (a small_gicp "general factor").
 *
 * Adds e(T) = 0.5 d^T I d to the registration cost, with d = [Log(R_p^T R), R_p^T (t - t_p)] the rotation and
 * translation of T relative to the predicted pose T_prior, in the predicted body frame, and I the information
 * ([rotation, translation] order, as small_gicp's H). Along directions the scan does not constrain (the axis of a
 * corridor) the result then stays at the prediction instead of following arbitrary nearest-neighbour pairs. A zero
 * information matrix is no prior.
 */
struct MotionPriorFactor
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Isometry3d T_prior = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();

  bool active() const
  {
    return !information.isZero(0.0);
  }

  Eigen::Matrix<double, 6, 1> residual(const Eigen::Isometry3d & T) const
  {
    const Eigen::Isometry3d D = T_prior.inverse() * T;
    const Eigen::AngleAxisd aa(D.linear());
    Eigen::Matrix<double, 6, 1> d;
    d.head<3>() = aa.angle() * aa.axis();
    d.tail<3>() = D.translation();
    return d;
  }

  double error(const Eigen::Isometry3d & T) const
  {
    const Eigen::Matrix<double, 6, 1> d = residual(T);
    return 0.5 * d.dot(information * d);
  }

  template <typename TargetPointCloud, typename SourcePointCloud, typename TargetTree>
  void update_linearized_system(
    const TargetPointCloud &,
    const SourcePointCloud &,
    const TargetTree &,
    const Eigen::Isometry3d & T,
    Eigen::Matrix<double, 6, 6> * H,
    Eigen::Matrix<double, 6, 1> * b,
    double * e) const
  {
    if (!active()) return;
    // T * exp(delta): the rotation residual grows by delta_rot (to first order, the residual being small)
    // and the translation residual by R_p^T R delta_trans
    const Eigen::Matrix<double, 6, 1> d = residual(T);
    Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Identity();
    J.bottomRightCorner<3, 3>() = T_prior.linear().transpose() * T.linear();
    *H += J.transpose() * information * J;
    *b += J.transpose() * information * d;
    *e += 0.5 * d.dot(information * d);
  }

  template <typename TargetPointCloud, typename SourcePointCloud>
  void update_error(const TargetPointCloud &, const SourcePointCloud &, const Eigen::Isometry3d & T, double * e) const
  {
    if (active()) *e += error(T);
  }
};

/**
 * @brief small_gicp's LevenbergMarquardtOptimizer for a registration with a general factor.
 *
 * Two differences from small_gicp's: the general factor's error is added to the candidate's error (small_gicp adds it
 * only to the error at the linearization point, so a step is accepted whenever the points alone improve), and the
 * result carries the points' own H, b and error, on which the callers' information analysis and error-per-inlier
 * gates are calibrated.
 */
struct GeneralFactorLmOptimizer
{
  template <
    typename TargetPointCloud,
    typename SourcePointCloud,
    typename TargetTree,
    typename CorrespondenceRejector,
    typename TerminationCriteria,
    typename Reduction,
    typename Factor,
    typename GeneralFactor>
  small_gicp::RegistrationResult optimize(
    const TargetPointCloud & target,
    const SourcePointCloud & source,
    const TargetTree & target_tree,
    const CorrespondenceRejector & rejector,
    const TerminationCriteria & criteria,
    Reduction & reduction,
    const Eigen::Isometry3d & init_T,
    std::vector<Factor> & factors,
    GeneralFactor & general_factor) const
  {
    double lambda = init_lambda;
    small_gicp::RegistrationResult result(init_T);
    for (int i = 0; i < max_iterations && !result.converged; i++) {
      auto [H, b, e] = reduction.linearize(target, source, target_tree, rejector, result.T_target_source, factors);
      const Eigen::Matrix<double, 6, 6> points_H = H;
      const Eigen::Matrix<double, 6, 1> points_b = b;
      double points_e = e;
      general_factor.update_linearized_system(target, source, target_tree, result.T_target_source, &H, &b, &e);

      bool success = false;
      for (int j = 0; j < max_inner_iterations; j++) {
        const Eigen::Matrix<double, 6, 1> delta =
          (H + lambda * Eigen::Matrix<double, 6, 6>::Identity()).ldlt().solve(-b);
        const Eigen::Isometry3d new_T = result.T_target_source * small_gicp::se3_exp(delta);
        const double new_points_e = reduction.error(target, source, new_T, factors);
        double new_e = new_points_e;
        general_factor.update_error(target, source, new_T, &new_e);
        if (new_e <= e) {
          result.converged = criteria.converged(delta);
          result.T_target_source = new_T;
          lambda /= lambda_factor;
          success = true;
          points_e = new_points_e;
          break;
        }
        lambda *= lambda_factor;
      }

      result.iterations = i;
      result.H = points_H;
      result.b = points_b;
      result.error = points_e;
      if (!success) break;
    }
    result.num_inliers =
      std::count_if(factors.begin(), factors.end(), [](const auto & factor) { return factor.inlier(); });
    return result;
  }

  int max_iterations = 20;
  int max_inner_iterations = 10;  ///< lambda trials per iteration (small_gicp's default)
  double init_lambda = 1e-3;  ///< small_gicp's default
  double lambda_factor = 10.0;  ///< small_gicp's default
};

/**
 * @brief small_gicp::align (GICP, preprocessed clouds) with a MotionPriorFactor.
 *
 * The prior stays centred on prior.T_prior wherever the optimization starts (@p init_T may be an earlier pass's
 * result). result.H and result.error are the points' own.
 */
inline small_gicp::RegistrationResult alignWithPrior(
  const small_gicp::PointCloud & target,
  const small_gicp::PointCloud & source,
  const small_gicp::KdTree<small_gicp::PointCloud> & target_tree,
  const Eigen::Isometry3d & init_T,
  const small_gicp::RegistrationSetting & setting,
  const MotionPriorFactor & prior)
{
  small_gicp::Registration<
    small_gicp::GICPFactor,
    small_gicp::ParallelReductionOMP,
    MotionPriorFactor,
    small_gicp::DistanceRejector,
    GeneralFactorLmOptimizer>
    registration;
  registration.reduction.num_threads = setting.num_threads;
  registration.rejector.max_dist_sq = setting.max_correspondence_distance * setting.max_correspondence_distance;
  registration.criteria.rotation_eps = setting.rotation_eps;
  registration.criteria.translation_eps = setting.translation_eps;
  registration.optimizer.max_iterations = setting.max_iterations;
  registration.general_factor = prior;
  return registration.align(target, source, target_tree, init_T);
}

/**
 * @brief Whether a match that reports "not converged" started at the optimum and could not leave it.
 *
 * small_gicp's Levenberg-Marquardt stops unconverged when no damping lowers the error. In its first iteration that
 * means the start is stationary to rounding, e.g. the same scan matched again from its own result (a frozen LiDAR).
 * Only that counts: no iteration done, the pose unchanged to the bit, and nearly every source point with a
 * correspondence.
 */
inline bool stuckAtOptimum(
  const small_gicp::RegistrationResult & result, const Eigen::Isometry3d & start, std::size_t source_points)
{
  constexpr double kMinInlierRatio = 0.9;
  return !result.converged && result.iterations == 0 && result.T_target_source.matrix() == start.matrix() &&
         source_points > 0 &&
         static_cast<double>(result.num_inliers) >= kMinInlierRatio * static_cast<double>(source_points);
}

/**
 * @brief Copy of a cloud's positions only, without normals, covariances and spare capacity.
 *
 * For keyframe storage: a preprocessed point takes 192 bytes, and every reader of a stored cloud recomputes the rest
 * from the positions.
 */
inline small_gicp::PointCloud::Ptr positionsOnly(const small_gicp::PointCloud & cloud)
{
  auto out = std::make_shared<small_gicp::PointCloud>();
  out->points.assign(cloud.points.begin(), cloud.points.end());
  return out;
}

}  // namespace eidos
