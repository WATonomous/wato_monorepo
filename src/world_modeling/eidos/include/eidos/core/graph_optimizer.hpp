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
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "eidos/utils/atomic_slot.hpp"
#include "eidos/utils/lock_free_pose.hpp"

namespace eidos
{

/**
 * @brief Owns the ISAM2 graph and allocates state keys.
 *
 * After each optimization it stores the latest pose in a LockFreePose and the values in an AtomicSlot,
 * which other threads may read. Everything else is called from the SLAM thread only.
 */
class GraphOptimizer
{
public:
  GraphOptimizer();

  /**
   * @brief Replace the graph by an empty ISAM2 with these settings. Call once before optimize().
   * @param prior_pose_cov Diagonal prior variances [x, y, z, roll, pitch, yaw].
   */
  void configure(
    rclcpp::Logger logger,
    double relinearize_threshold,
    int relinearize_skip,
    const std::vector<double> & prior_pose_cov);

  /**
   * @brief Clear the graph and the optimized pose and values for a new tracking session.
   *
   * The state index is kept: keys are never reused within a process, so a factor that still names a key
   * of an earlier session cannot refer to a state of the new one.
   */
  void reset();

  /// @brief Raise the next createState() index to at least first_free_index, for example above the keys
  ///        of a loaded prior map.
  void reserveStateIndices(uint64_t first_free_index);

  /**
   * @brief Add factors and values, run ISAM2, store the results in getOptimizedPose() and
   *        getOptimizedValues().
   *
   * If GTSAM throws (for example IndeterminantLinearSystemException), ISAM2 has already taken in part of
   * the update and cannot be reused. It is then rebuilt from the factors and estimate it held before this
   * call, and this call's factors and values are discarded.
   * @param latest_key       Key whose optimized pose goes to getOptimizedPose().
   * @param num_iterations   ISAM2 update iterations.
   * @param extra_iterations Further iterations after those, for loop closures and corrections.
   * @return All optimized values, or std::nullopt if the update failed (see lastError()).
   */
  std::optional<gtsam::Values> optimize(
    const gtsam::NonlinearFactorGraph & factors,
    const gtsam::Values & values,
    gtsam::Key latest_key,
    int num_iterations,
    int extra_iterations = 0);

  /// @brief Latest optimized pose of latest_key, readable from any thread.
  const LockFreePose & getOptimizedPose() const
  {
    return optimized_pose_;
  }

  /// @brief Latest optimized values, readable from any thread.
  const AtomicSlot<gtsam::Values> & getOptimizedValues() const
  {
    return optimized_values_;
  }

  /// @brief Optimized pose of key. Throws if key has no estimate.
  gtsam::Pose3 getPose(gtsam::Key key) const;

  int numFactors() const;

  /// @brief Whether the ISAM2 graph holds a variable for key.
  bool hasKey(gtsam::Key key) const;

  /// @brief Message of the latest failed optimize().
  const std::string & lastError() const
  {
    return last_error_;
  }

  /**
   * @brief Whether the latest optimize() failed and the previous graph could not be rebuilt either, so
   *        the graph is now empty. The caller must then anchor the next state and drop links to old keys.
   */
  bool lastRollbackClearedGraph() const
  {
    return last_rollback_cleared_;
  }

  /// @brief Index N of the key Symbol('x', N) that createState() returns next.
  uint64_t getNextStateIndex() const
  {
    return next_state_index_;
  }

  /// @brief Allocate the next state key Symbol('x', N). The arguments are not used.
  gtsam::Key createState(double timestamp, const std::string & owner);

  const std::vector<double> & getPriorPoseCov() const
  {
    return prior_pose_cov_;
  }

private:
  /// @brief Replace ISAM2 by one rebuilt from its first num_factors factors and current_estimate_.
  void rollback(size_t num_factors);

  gtsam::ISAM2Params makeParams() const;

  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::Values current_estimate_;
  double relinearize_threshold_ = 0.1;
  int relinearize_skip_ = 1;
  LockFreePose optimized_pose_;
  AtomicSlot<gtsam::Values> optimized_values_;
  rclcpp::Logger logger_{rclcpp::get_logger("graph_optimizer")};
  std::string last_error_;
  bool last_rollback_cleared_ = false;
  std::vector<double> prior_pose_cov_;
  uint64_t next_state_index_ = 0;
};

}  // namespace eidos
