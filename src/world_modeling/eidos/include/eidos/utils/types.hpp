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

#include <pcl/kdtree/kdtree_flann.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#define PCL_NO_PRECOMPILE
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace eidos
{

/// Keyframe position point.
using PointType = pcl::PointXYZI;

/// Keyframe pose: position, roll/pitch/yaw in rad, and sensor time in s.
struct PointXYZIRPYT
{
  PCL_ADD_POINT4D
  PCL_ADD_INTENSITY
  float roll;
  float pitch;
  float yaw;
  double time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

using PoseType = PointXYZIRPYT;

/**
 * @brief EidosNode states. Values match the eidos_msgs/msg/SlamStatus constants.
 *
 * InitSequencer moves the node through them:
 * - INITIALIZING to WARMING_UP when on_activate() calls InitSequencer::reset().
 * - WARMING_UP to RELOCALIZING when every factor plugin isReady() and a prior map is loaded.
 * - WARMING_UP to TRACKING when every factor plugin isReady() and there is no prior map.
 * - RELOCALIZING to TRACKING when a relocalization plugin succeeds or the timeout expires.
 */
enum class SlamState
{
  INITIALIZING = 0,
  WARMING_UP = 1,
  RELOCALIZING = 2,
  TRACKING = 3
};

/// @brief How the current tracking session was started. Values match SlamStatus INIT_*.
enum class InitSource : uint8_t
{
  NONE = 0,  ///< Tracking has not started since the last activation
  NO_PRIOR_MAP = 1,  ///< No prior map: tracking started at the origin (normal SLAM start)
  RELOCALIZED = 2,  ///< A relocalization plugin located the vehicle in the prior map
  TIMEOUT_IDENTITY = 3  ///< Relocalization timed out; tracking started at the prior map's origin
};

/// @brief Start of a tracking session, handed from InitSequencer to EidosNode and the factor plugins.
struct TrackingStart
{
  gtsam::Pose3 pose;  ///< Initial pose in the map frame.
  InitSource source = InitSource::NONE;  ///< How the pose was obtained.
  std::string relocalization_plugin;  ///< Name of the plugin that relocalized (RELOCALIZED only).
  double relocalization_fitness = 0.0;  ///< Fitness reported by that plugin (RELOCALIZED only).
  int relocalization_keyframe = -1;  ///< Matched prior-map keyframe index (RELOCALIZED only).
  /// Sensor time (s) at which `pose` was valid, if known. The vehicle may have moved since.
  std::optional<double> pose_stamp;
};

/// @brief The new state a FactorPlugin::latchFactor() call is about.
struct LatchContext
{
  gtsam::Key key;  ///< Key of the new state.
  double timestamp;  ///< Sensor time of the new state.
  /// Initial estimate of the new state. estimator_pose_ still holds the previous state's pose at latch time.
  gtsam::Pose3 initial_pose;
  std::string owner;  ///< Name of the plugin that created the state.
  double loose_link_variance = 0.0;  ///< The creator's StampedFactorResult::loose_link_variance.
};

/// @brief Return type of FactorPlugin::produceFactor().
struct StampedFactorResult
{
  /// Sensor time (s). If set, EidosNode creates a new state at this time; if not, the factors are
  /// added without a new state.
  std::optional<double> timestamp;

  /// GTSAM factors to add to the graph.
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;

  /// Initial values of the new variables.
  gtsam::Values values;

  /// The result holds a loop closure factor: the optimizer runs isam2.loop_closure_iterations extra
  /// iterations and plugins get graph_corrected = true. Applies to results with and without a new state.
  bool loop_closure = false;

  /// The result holds a correction factor, such as a GPS unary. Like loop_closure, with
  /// isam2.correction_iterations extra iterations.
  bool correction = false;

  /// Set by a state creator that placed its state at a guess instead of a measurement: translation variance
  /// per axis (m^2) of the loose factor to the state before. 0 otherwise. Latching plugins read it from
  /// LatchContext.
  double loose_link_variance = 0.0;
};

}  // namespace eidos

POINT_CLOUD_REGISTER_POINT_STRUCT(
  eidos::PointXYZIRPYT,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, roll, roll)(float, pitch, pitch)(
    float, yaw, yaw)(double, time, time))
