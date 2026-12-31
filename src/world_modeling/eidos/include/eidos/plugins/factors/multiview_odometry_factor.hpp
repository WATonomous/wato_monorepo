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
#include <gtsam/linear/NoiseModel.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <deque>
#include <Eigen/Core>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <eidos_msgs/msg/loop_closure_measurement.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/visual/lidar_depth.hpp"
#include "eidos/plugins/visual/visual_keyframes.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

/**
 * @brief Keyframes and odometry from camera images, through a multi-view model service.
 *
 * Two modes (`mode`):
 *
 * **create** (default): a state-creating plugin that needs no lidar. A worker thread picks
 * keyframes at camera frame times: the first once tracking begins, then whenever the GPS shows
 * keyframe_distance of travel since the previous one, or keyframe_max_interval has passed. The pose
 * service (perception's map_anything server) measures the rig's motion from the previous keyframe's
 * images to the new one's, and returns the new keyframe's dense coloured points. produceFactor()
 * then creates the state, at the images' time, with a BetweenFactor<Pose3> from the previous one
 * and the measured motion as its initial value. The points are stored under `<name>/cloud` for
 * KeyframeMapVisualization.
 *
 * A measurement that fails or is rejected (too few cameras, cameras disagreeing) is not used: with
 * create_without_measurement the state is still created and other plugins (e.g. ImuFactor) must
 * constrain it; otherwise the keyframe is dropped and the next one is measured from the previous. If
 * that keeps failing, the chain starts again from newer images, with a loose link over the gap.
 * When measuring takes longer than the keyframes are apart, keyframes are skipped (max_lag).
 * With add_factors false (shadow mode) every keyframe becomes a state and no visual factor is
 * added, so other plugins can be compared on the same keyframes.
 *
 * **latch**: the keyframes are the states other plugins create (e.g. LisoFactor's). Every new
 * state is queued in latchFactor(); the worker takes the images nearest to its time, measures the
 * motion from the previous keyframe's images, moves both ends from the images' times to the states'
 * times (constant velocity along the neighbouring keyframes, motionSinceKeyframe()), and the
 * BetweenFactor between the two states is delivered on a later latchFactor() call. When no other
 * plugin creates a state while the GPS shows fallback_distance of travel (e.g. the lidar is out),
 * the plugin creates keyframes itself as in create mode, measured from the previous keyframe of
 * whichever kind, until another plugin creates a state again. One chain of keyframes runs through
 * both kinds.
 *
 * Every measurement is published on `<name>/measurement` (candidate_source "consecutive"), with the
 * graph's relative pose of the same two states once optimized.
 *
 * With bias.enabled, every measured keyframe also gets a bias vector C(i) = gtsam::Symbol('c', i):
 * translation scale, yaw per metre and rotation scale of the measurements
 * (BiasedRelativePoseFactor). The first has a zero-mean prior, each later one a random walk from the
 * previous. Other plugins (IMU, GPS, lidar) make it observable; its estimate is published on
 * `<name>/bias`.
 */
class MultiViewOdometryFactor : public FactorPlugin
{
public:
  MultiViewOdometryFactor() = default;
  ~MultiViewOdometryFactor() override;

  /// @brief Declare parameters, subscribe to the cameras and the GPS, create the publisher.
  void onInitialize() override;

  /// @brief Start the keyframe worker.
  void activate() override;

  /// @brief Stop the worker and drop pending keyframes.
  void deactivate() override;

  /**
   * @brief Create mode: whether the pose service is up and every camera has sent images.
   *
   * Waiting for them keeps the start pose from being old when the first keyframe is made. After
   * ready_timeout it is true anyway: a missing camera must not stop the other plugins from tracking.
   * Latch mode never holds tracking back.
   */
  bool isReady() const override;

  /// @brief Create the next measured keyframe as a state, if one is ready (create mode, and
  /// fallback keyframes in latch mode).
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  /// @brief Latch mode: queue the new state for measuring and deliver the finished measurements.
  StampedFactorResult latchFactor(gtsam::Key key, double timestamp) override;

  /// @brief Start choosing keyframes.
  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /// @brief Remember optimized poses and publish the measurements of optimized states.
  void onOptimizationComplete(const gtsam::Values & values, bool graph_corrected) override;

  /// @brief Bias key of a state key (same index, character 'c').
  static gtsam::Key biasKey(gtsam::Key state);

private:
  /// Latched to another plugin's states, nothing corrects the camera's heading error without bias states and GNSS: warn.
  void warnUncorrectedLatch() const;

  enum class Mode
  {
    kCreate,
    kLatch
  };

  /// Link over a stretch that could not be measured: a guess, loose enough never to compete with a measurement.
  struct LooseLink
  {
    gtsam::Pose3 motion;
    double sigma = 0.0;  ///< m
  };

  /// Latch mode, keyframe_trigger camera: how far the looks have followed the vehicle without making a state.
  struct Reached
  {
    double stamp = 0.0;
    gtsam::Pose3 motion;  ///< since the anchor
    gtsam::Pose3 travelled;  ///< the same without the stretches over kMaxCountedGapSec that no look covers
    double unseen = 0.0;  ///< s since the anchor that no look covers
  };

  /// A keyframe that has been measured and waits to become a state.
  struct Keyframe
  {
    VisualFrameSet frames;
    std::optional<VisualPoseEstimate> estimate;  ///< motion from the previous keyframe
    std::string reject;  ///< why estimate is not used (empty if it is)
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud;
    std::optional<LooseLink> loose;  ///< set for a new anchor: its only link to the previous keyframe
  };

  /// A measurement between two states: waiting for delivery (latch mode), then for both states to
  /// be optimized, to be published.
  struct Pending
  {
    gtsam::Key from;
    gtsam::Key to;
    double from_stamp;
    double to_stamp;
    VisualPoseEstimate estimate;  ///< a_from_b between the two states' times
    std::string reject;
    bool added = false;
  };

  /// Latch mode: a state created by another plugin, waiting to be measured.
  struct LatchedState
  {
    gtsam::Key key;
    double stamp;
    std::chrono::steady_clock::time_point queued;
  };

  /// Latch mode: a keyframe the worker proposes to create because no other plugin creates states.
  struct Fallback
  {
    Keyframe keyframe;  ///< estimate: motion from the anchor's state time to this keyframe's
    gtsam::Key anchor;
    double anchor_stamp;
  };

  /// Latch mode: what the SLAM loop did with the proposed fallback keyframe.
  enum class Verdict
  {
    kNone,
    kCreated,
    kDropped
  };

  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /// @brief Create mode, before tracking: end isReady()'s wait ready_timeout after wait_start (node
  /// time; set here at the first call with a running clock).
  void limitWait(double & wait_start);

  /// @brief Create mode: choose, measure and queue keyframes until stopped.
  void workLoop();

  /// @brief Latch mode: measure the states of other plugins, fill in when there are none.
  void latchLoop();

  /**
   * @brief Time of the next keyframe after the previous one at `after`.
   *
   * The first GPS fix at least `distance` from where the vehicle was at `after`, or `max_interval`
   * after it (0: never), whichever comes first, and not before `not_before`. nullopt while neither
   * is known yet. With keyframe_trigger camera the time the last measured speed needs for `distance`
   * replaces the GPS (worker thread only).
   */
  std::optional<double> nextKeyframeTime(double after, double not_before, double distance, double max_interval) const;

  /**
   * @brief Images for a keyframe due at t: those nearest to it, or the newest when t is more than max_lag behind them.
   * @param after The images must be newer than this.
   * @param not_before Moved on when a camera has no image near t.
   * @return nullopt if there are none (yet); has waited a little if they are still to come.
   */
  std::optional<VisualFrameSet> chooseFrames(double t, double after, double & not_before);

  /// @brief Warn that measuring takes longer than the keyframes are apart, with the lag (s).
  void warnBehind(double lag, const char * skipped);

  /**
   * @brief Note that the motion from the anchor to frames could not be measured.
   *
   * After kNewAnchorLooks in a row, and once the anchor is kNewAnchorAgeSec old, frames become the candidate for a new
   * anchor: from an ever older one the images only get harder to match.
   * @param at_once Make them the candidate after the first failed look.
   */
  void lookFailed(const VisualFrameSet & frames, std::vector<sensor_msgs::msg::PointCloud2> depth, bool at_once);

  /// @brief Log why the look between two image times was rejected.
  void logRejected(
    double from, double to, const std::optional<VisualPoseEstimate> & estimate, const std::string & reason) const;

  /**
   * @brief Latch mode, keyframe_trigger camera: time of the next look from another plugin's state.
   *
   * When the last measured speed makes fallback_distance and a bit since the anchor, but at least kProbeStepSec
   * and at most keyframe_max_interval after `last`, the images of the look before (or the anchor).
   */
  double nextProbe(double last) const;

  /**
   * @brief One look from the candidate anchor to the next keyframe.
   *
   * If it can be measured, the candidate becomes a keyframe with a LooseLink to the anchor, otherwise the newer images
   * become the candidate. So no state is made while nothing can be measured.
   * @param not_before As for nextKeyframeTime().
   * @param distance Travel since the anchor (m) that the new keyframe needs. Short of it, the next look goes on from the
   *   newer images if the vehicle moves and the anchor is too far back, so slow driving adds up; else from the anchor.
   * @return The new keyframe, or nullopt.
   */
  std::optional<Keyframe> tryCandidate(double & not_before, double distance);

  /// @brief Forget the candidate and all looks from the anchor: there is a new one.
  void clearCandidate();

  /// @brief Lidar depth for a frame set, once the lidar has fired past its images (empty without
  /// depth.enabled; images get no points while the lidar is silent).
  std::vector<sensor_msgs::msg::PointCloud2> depthFor(const VisualFrameSet & frames);

  /**
   * @brief Measure the rig motion from a to b and check it.
   * @param reject Set to why the estimate is not to be used (empty if it is).
   * @param cloud_out Set to b's dense points if they were asked for and the estimate is used.
   * @return The estimate (also when rejected), or nullopt if the service failed.
   */
  std::optional<VisualPoseEstimate> measure(
    const VisualFrameSet & a,
    const std::vector<sensor_msgs::msg::PointCloud2> & depth_a,
    const VisualFrameSet & b,
    const std::vector<sensor_msgs::msg::PointCloud2> & depth_b,
    const VisualCloudRequest & cloud,
    std::string & reject,
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr & cloud_out);

  /// @brief Whether the estimate passes the quality checks; sets reason otherwise.
  bool check(const VisualPoseEstimate & estimate, std::string & reason) const;

  gtsam::SharedNoiseModel noiseFor(double distance) const;

  /// @brief Bias value of state key and its prior (first) or random walk from the previous bias.
  void addBias(StampedFactorResult & result, gtsam::Key key, double stamp);

  /// @brief The (biased) between factor of a measurement; returns the initial value of `to` if
  /// `from_pose` is given.
  std::optional<gtsam::Pose3> addMeasurement(
    StampedFactorResult & result,
    gtsam::Key from,
    gtsam::Key to,
    double to_stamp,
    const gtsam::Pose3 & motion,
    const std::optional<gtsam::Pose3> & from_pose);

  /// @brief The factor that holds a new anchor, from the previous keyframe's state.
  static void addLooseLink(StampedFactorResult & result, gtsam::Key from, gtsam::Key to, const LooseLink & link);

  /// @brief Optimized pose of a keyframe from the map, if it is there.
  std::optional<gtsam::Pose3> keyframePose(gtsam::Key key) const;

  StampedFactorResult produceFallback(gtsam::Key key);

  /// @brief Latch mode: add the finished measurements (in chain order) to a result.
  void deliverMeasured(StampedFactorResult & result);

  void publish(const Pending & pending, const gtsam::Values & values);

  void logCounters();

  // ---- Inputs ----
  std::unique_ptr<VisualKeyframes> keyframes_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp_lifecycle::LifecyclePublisher<eidos_msgs::msg::LoopClosureMeasurement>::SharedPtr measurement_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr bias_pub_;

  // ---- GPS travel (guarded by gps_mtx_) ----
  mutable std::mutex gps_mtx_;
  std::deque<std::pair<double, Eigen::Vector2d>> gps_;  ///< (stamp, UTM easting/northing)

  // ---- Worker ----
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::atomic<bool> tracking_{false};
  std::atomic<bool> restart_{false};  ///< tracking began again: the worker forgets its anchor
  std::atomic<bool> wait_over_{false};  ///< create mode: isReady() no longer waits
  std::atomic<bool> graph_has_states_{false};  ///< any plugin has made a state since tracking began
  std::atomic<bool> start_pose_ages_{false};  ///< tracking began at a pose in a prior map
  std::atomic<double> tracking_start_{0.0};  ///< node time tracking began
  std::optional<VisualFrameSet> anchor_;  ///< worker thread only: the previous keyframe's images
  std::vector<sensor_msgs::msg::PointCloud2> anchor_depth_;  ///< worker thread only: and their lidar depth
  std::optional<gtsam::Key> anchor_key_;  ///< worker thread only (latch mode): the previous keyframe's state
  double anchor_stamp_ = 0.0;  ///< worker thread only (latch mode): its time
  bool anchor_own_ = false;  ///< worker thread only (latch mode): a fallback keyframe of this plugin
  double camera_speed_ = 0.0;  ///< worker thread only: m/s of the last accepted measurement (0: none yet)
  std::size_t failed_looks_ = 0;  ///< worker thread only: from the anchor, since the last one that worked
  std::optional<VisualFrameSet> candidate_;  ///< worker thread only: images that may become a new anchor
  std::vector<sensor_msgs::msg::PointCloud2> candidate_depth_;  ///< worker thread only: and their lidar depth
  std::optional<Reached> reached_;  ///< worker thread only
  std::unique_ptr<LidarDepth> depth_;  ///< null unless depth.enabled

  // ---- Shared between the worker and the SLAM loop (guarded by ready_mtx_) ----
  std::mutex ready_mtx_;
  std::deque<Keyframe> ready_;  ///< create mode: measured keyframes waiting for produceFactor
  std::deque<LatchedState> latched_;  ///< latch mode: states waiting to be measured
  std::deque<Pending> measured_;  ///< latch mode: measurements waiting for delivery
  std::optional<Fallback> fallback_;  ///< latch mode: proposed keyframe waiting for produceFactor
  Verdict verdict_ = Verdict::kNone;
  gtsam::Key verdict_key_ = 0;
  double newest_state_stamp_ = -1.0;  ///< latch mode: newest state of any plugin (-1: none yet)

  // ---- SLAM thread ----
  std::optional<gtsam::Key> prev_key_;  ///< create mode: previous keyframe's state
  double prev_stamp_ = 0.0;
  std::optional<gtsam::Pose3> prev_pose_;  ///< optimized pose of prev_key_, once known
  std::optional<gtsam::Key> own_key_;  ///< latch mode: newest state this plugin created
  std::optional<gtsam::Key> last_bias_key_;  ///< state whose bias is the newest (bias.enabled)
  double last_bias_stamp_ = 0.0;
  gtsam::Vector3 bias_ = gtsam::Vector3::Zero();  ///< newest bias estimate (bias.enabled)
  std::deque<Pending> pending_;

  // ---- Counters ----
  struct Counters
  {
    std::atomic<std::size_t> keyframes{0}, measured{0}, failed{0}, rejected{0}, dropped{0}, no_images{0};
    std::atomic<std::size_t> skips{0}, new_anchors{0};
    std::atomic<std::size_t> depth_points{0}, depth_sets{0}, not_deskewed{0};
    std::atomic<std::size_t> latched{0}, fallback{0}, fallback_dropped{0};
  } counters_;

  std::chrono::steady_clock::time_point last_log_{};

  // ---- Parameters ----
  Mode mode_ = Mode::kCreate;
  std::string cloud_key_;
  std::string base_link_frame_;
  double time_offset_ = 0.0;  ///< s: an image was taken at its stamp + time_offset
  double keyframe_distance_ = 5.0;
  double keyframe_max_interval_ = 1.0;
  bool camera_trigger_ = false;  ///< keyframes by the camera's own measured motion instead of GPS travel
  double fallback_distance_ = 10.0;  ///< latch mode: GPS travel without states before creating (0: never)
  double max_lag_ = 1.0;  ///< s behind the newest images before keyframes are skipped (0: never)
  double max_frame_wait_ = 0.5;  ///< latch mode: s a silent camera may delay measuring a state
  bool add_factors_ = true;
  bool create_without_measurement_ = false;
  VisualCloudRequest cloud_request_;
  int cloud_every_n_ = 1;
  int min_cameras_ = 2;
  double max_trans_spread_ = 1.0;
  double max_rot_spread_ = 0.05;
  double rot_sigma_ = 0.008;
  double trans_sigma_ = 0.05;
  double trans_sigma_per_m_ = 0.07;
  bool bias_enabled_ = false;
  std::vector<double> bias_prior_sigma_{0.1, 0.002, 0.1};
  std::vector<double> bias_random_walk_{0.002, 2e-5, 0.002};
  std::string robust_kernel_ = "huber";
  double robust_k_ = 1.345;
  std::size_t max_ready_ = 30;
  double ready_timeout_ = 30.0;  ///< create mode: s isReady() waits for the service and the cameras
};

}  // namespace eidos
