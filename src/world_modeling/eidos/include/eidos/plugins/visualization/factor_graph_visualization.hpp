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

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/base_visualization_plugin.hpp"

namespace eidos
{

/**
 * @brief Publishes factor graph state markers for RViz.
 *
 * States and edges are sent as list markers, one per range of MarkerParams::chunk_size state indices, so
 * that a growing graph only changes the newest ones. Each publish carries only the markers that changed
 * (MarkerDiff); the whole graph is sent every full_refresh_period seconds and when a subscriber joins.
 */
class FactorGraphVisualization : public VisualizationPlugin
{
public:
  FactorGraphVisualization() = default;
  ~FactorGraphVisualization() override = default;

  /// @brief Settings for buildMarkers().
  struct MarkerParams
  {
    std::string frame_id;
    double state_scale = 1.0;
    double line_width = 0.5;
    bool windowed = false;  ///< Only draw states within window_radius of the newest state.
    double window_radius = 50.0;
    bool show_labels = false;  ///< One text marker per drawn state (and per GPS state).
    /// State indices per state and edge list marker; points per GPS list marker.
    std::size_t chunk_size = 64;
  };

  /// @brief Moves up to this fraction of the sphere size are not re-sent (not visible).
  static constexpr double kMoveToleranceRatio = 0.1;

  /// @brief Tolerance for MarkerDiff in m per axis: kMoveToleranceRatio x state_scale.
  static double moveTolerance(const MarkerParams & params);

  /// @brief Turns the complete marker set of each render into the changes since the last publish.
  class MarkerDiff
  {
  public:
    /**
     * @brief Markers to publish for a complete set from buildMarkers().
     * @param markers   Every marker of the current render (ADD only, unique ns/id).
     * @param refresh   Return DELETEALL followed by every marker (for new or out-of-sync viewers).
     * @param tolerance Moves of at most this much (m, per axis) count as unchanged.
     * @return Without refresh: the changed markers, and a DELETE for each one that is no longer in the set.
     */
    visualization_msgs::msg::MarkerArray update(
      const visualization_msgs::msg::MarkerArray & markers, bool refresh, double tolerance);

    /// @brief Forget what was sent (the next update() should be a refresh).
    void clear()
    {
      sent_.clear();
    }

  private:
    std::map<std::pair<std::string, int32_t>, visualization_msgs::msg::Marker> sent_;
  };

  /**
   * @brief Build the complete marker set for one render.
   *
   * Only 'x' keys are drawn. In windowed mode the window is centered on the newest state, and an edge is
   * drawn when at least one of its ends is inside.
   *
   * State list marker c holds the states with index in [c, c + 1) x params.chunk_size, edge list marker c the
   * edges whose newer end is in that range. Labels have the state index as id.
   *
   * @param values     Optimized values.
   * @param key_owners Owner plugin per key, for the state color and label.
   * @param edges      Deduplicated edges (MapManager::getEdges()).
   * @param gps_keys   Keys that carry a GPS factor.
   * @param params     Marker settings.
   * @param stamp      Header stamp.
   */
  static visualization_msgs::msg::MarkerArray buildMarkers(
    const gtsam::Values & values,
    const std::map<gtsam::Key, std::string> & key_owners,
    const std::vector<MapManager::Edge> & edges,
    const std::vector<gtsam::Key> & gps_keys,
    const MarkerParams & params,
    const rclcpp::Time & stamp);

  /// @brief Declare ROS parameters (scale, line width, mode) and create the marker publisher.
  void onInitialize() override;

protected:
  void onActivate() override;

  /// @brief Clean up on deactivation.
  void onDeactivate() override;

  /**
   * @brief Render factor graph state as RViz markers.
   *
   * Publishes optimized poses as sphere markers and factor connections
   * (between-factors, loop closures) as line markers. Supports "full" and
   * "windowed" modes. Sends only what changed, and only if anyone subscribes.
   *
   * @param optimized_values Latest optimized GTSAM Values for pose lookups.
   */
  void render(const gtsam::Values & optimized_values) override;

private:
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;

  MarkerParams params_;
  double publish_rate_ = 1.0;
  double full_refresh_period_ = 10.0;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};

  // Render (timer) thread only, except reset_requested_ (set by onActivate).
  MarkerDiff diff_;
  std::atomic<bool> reset_requested_{true};
  bool refresh_pending_ = true;
  std::size_t last_subscription_count_ = 0;
  rclcpp::Time last_refresh_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace eidos
