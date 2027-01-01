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

// The real LISO plugin in the real SLAM loop, over scripted scans with a gap: which matches after the
// gap may tie the graph together.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/liso_factor.hpp"
#include "eidos/plugins/plugin_registry.hpp"

namespace eidos
{

/// The SLAM loop without its timer, and the plugin list.
struct EidosNodeTestPeer
{
  EidosNode & node;

  std::vector<std::shared_ptr<FactorPlugin>> & plugins()
  {
    return node.registry_.factor_plugins;
  }

  void begin()
  {
    node.beginTracking(gtsam::Pose3());
  }

  std::size_t ties() const
  {
    return node.loose_ties_;
  }

  void tick(double timestamp)
  {
    node.handleTracking(timestamp);
  }

  MapManager & map()
  {
    return node.map_manager_;
  }

  GraphOptimizer & graph()
  {
    return node.graph_optimizer_;
  }

  const std::atomic<SlamState> & state() const
  {
    return node.state_;
  }
};

/// Scans without a subscription.
struct LisoFactorTestPeer
{
  LisoFactor & liso;

  void scan(const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
  {
    liso.lidarCallback(msg);
  }

  void imu(const sensor_msgs::msg::Imu::SharedPtr & msg)
  {
    liso.imuCallback(msg);
  }

  gtsam::Pose3 lastMatch() const
  {
    return liso.last_matched_pose_;
  }

  double lastMatchTime() const
  {
    return liso.last_match_time_;
  }

  /// Stamps of the other plugins' states it could start over from
  std::vector<double> startStamps() const
  {
    std::vector<double> stamps;
    for (const auto & state : liso.graph_states_) stamps.push_back(state.stamp);
    return stamps;
  }

  bool nothingToStartFrom() const
  {
    return liso.graph_states_.empty() && liso.next_graph_states_.empty();
  }

  /// Forward speed for the next guess, if it is known
  std::optional<double> speed() const
  {
    return liso.has_forward_speed_ ? std::optional<double>(liso.forward_speed_) : std::nullopt;
  }

  std::size_t reacquisitions() const
  {
    return liso.reacquisitions_;
  }

  /// The states whose clouds would make up the submap at the newest of `keys`.
  std::vector<gtsam::Key> submapStates(const std::vector<gtsam::Key> & keys)
  {
    return liso.collectRecentStates(keys.back(), 40.0);
  }
};

namespace
{

constexpr double kStart = 1000.0;  // stamps are not near zero
constexpr double kSpeed = 10.0;  // m/s
constexpr double kPeriod = 20.0;  // m, the street looks the same again after this

/// A street along x with a building corner and a post on each side of every block, seen from x = `at`.
sensor_msgs::msg::PointCloud2::SharedPtr scanFrom(double at, double t)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const double range = 45.0;
  auto add = [&](double x, double y, double z) {
    if (std::abs(x - at) < range) {
      cloud.emplace_back(static_cast<float>(x - at), static_cast<float>(y), static_cast<float>(z));
    }
  };
  const int first = static_cast<int>(std::floor((at - range) / kPeriod));
  for (int block = first; block <= first + 6; ++block) {
    const double x0 = block * kPeriod;
    for (double x = 0.0; x < kPeriod; x += 0.6) {
      for (double y = -8.0; y <= 8.0; y += 0.8) add(x0 + x, y, -1.8);  // road
      const double wall = x < 9.0 ? 8.0 : 12.0;
      for (double z = -1.8; z < 4.0; z += 0.6) {
        add(x0 + x, wall, z);
        add(x0 + x, -wall - 1.0, z);
      }
    }
    for (double y = 8.0; y <= 12.0; y += 0.5) {  // walls across the street direction
      for (double z = -1.8; z < 4.0; z += 0.6) {
        add(x0 + 9.0, y, z);
        add(x0 + 9.0, -y - 1.0, z);
      }
    }
  }
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "lidar";
  msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
  return msg;
}

/// Where the car is: `gap` seconds without scans from gapStart() on, during which it covers `gap_distance`.
struct Drive
{
  double gap;
  double gap_distance;
  bool parked = false;  ///< instead: 2 s at rest, 4 m/s^2 up to kSpeed, which it also keeps in the gap

  double gapStart() const
  {
    return parked ? 7.0 : 3.0;
  }

  double x(double t) const
  {
    if (parked) {
      if (t < 2.0) return 0.0;
      if (t < 4.5) return 2.0 * (t - 2.0) * (t - 2.0);
      return 12.5 + kSpeed * (t - 4.5);
    }
    if (t <= 3.0) return kSpeed * t;
    if (t < 3.0 + gap) return 3.0 * kSpeed + gap_distance * (t - 3.0) / gap;
    return 3.0 * kSpeed + gap_distance + kSpeed * (t - 3.0 - gap);
  }
};

/// An absolute position with every state (GPS-like). With a `shift` it is exact, and says from 6 s on
/// that the street is that much further left.
class Position : public FactorPlugin
{
public:
  Position(const Drive & drive, double shift)
  : drive_(drive)
  , shift_(shift)
  {
    name_ = "position";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    StampedFactorResult result;
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, shift_ > 0.0 ? 0.02 : 1.0);
    const double y = t - kStart > 6.0 ? shift_ : 0.0;
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(drive_.x(t - kStart), y, 0)), noise));
    result.correction = shift_ > 0.0;
    return result;
  }

private:
  Drive drive_;
  double shift_;
};

/// Another plugin's states: many, and without a LiDAR cloud.
class Cloudless : public FactorPlugin
{
public:
  explicit Cloudless(const Drive & drive)
  : drive_(drive)
  {
    name_ = "cloudless";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult produceFactor(gtsam::Key key, double now) override
  {
    StampedFactorResult result;
    result.timestamp = now - 0.01;
    result.values.insert(key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(drive_.x(now - 0.01 - kStart), 0, 0)));
    return result;
  }

private:
  Drive drive_;
};

/// LISO, keeping what its factors say.
class RecordedLiso : public LisoFactor
{
public:
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override
  {
    auto result = LisoFactor::produceFactor(key, timestamp);
    for (const auto & factor : result.factors) {
      if (const auto * between = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3> *>(factor.get())) {
        worst_sideways_motion = std::max(worst_sideways_motion, std::abs(between->measured().y()));
      }
    }
    return result;
  }

  double worst_sideways_motion = 0.0;
};

struct Options
{
  double max_match_gap = 0.0;
  double reacquire_gap = 1.0;
  double delay = 0.0;  ///< state_reorder_delay
  double shift = 0.0;  ///< of Position
  bool cloudless = false;  ///< a second plugin creates states
};

struct Outcome
{
  std::vector<double> t, x;  ///< states: stamp since the start, optimized position along the street
  std::vector<double> error;  ///< x minus the true one
  std::size_t reacquisitions = 0;
  std::vector<double> y;
  double worst_sideways_motion = 0.0;  ///< in LISO's BetweenFactors; the car drives straight on
  std::size_t submap_states = 0;  ///< at the end
  std::size_t submap_clouds = 0;  ///< those of them that have a cloud

  double worst() const
  {
    double worst = 0.0;
    for (const double e : error) worst = std::max(worst, std::abs(e));
    return worst;
  }
};

/// Scans at 10 Hz for 3 s (parked: 7 s), a gap, then 2 s (3 s) more.
Outcome run(const Drive & drive, const Options & setup)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.submap_radius", 40.0);
  options.append_parameter_override("liso_factor.reacquire.gap", setup.reacquire_gap);
  options.append_parameter_override("liso_factor.reacquire.max_match_gap", setup.max_match_gap);
  options.append_parameter_override("liso_factor.max_submap_states", 4);
  options.append_parameter_override("state_reorder_delay", setup.delay);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
  mount.header.frame_id = "base_footprint";
  node->get_parameter("frames.base_link", mount.header.frame_id);
  mount.child_frame_id = "lidar";
  mount.transform.rotation.w = 1.0;
  tf.setTransform(mount, "test", true);

  LockFreePose estimate;
  auto liso = std::make_shared<RecordedLiso>();
  liso->initialize(
    "liso_factor",
    node,
    &tf,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
    &peer.map(),
    &estimate,
    &peer.state());
  liso->activate();
  peer.plugins() = {liso, std::make_shared<Position>(drive, setup.shift)};
  if (setup.cloudless) peer.plugins().push_back(std::make_shared<Cloudless>(drive));
  peer.begin();

  LisoFactorTestPeer scans{*liso};
  for (int i = 0; 0.1 * i <= (drive.parked ? 10.0 : 5.0) + drive.gap + 1e-6; ++i) {
    const double start = drive.gapStart();
    const double t = 0.1 * i;
    if (t < start + 1e-6 || t > start + drive.gap - 1e-6) scans.scan(scanFrom(drive.x(t), kStart + t));
    peer.tick(kStart + t);
  }

  Outcome out;
  out.reacquisitions = scans.reacquisitions();
  out.worst_sideways_motion = liso->worst_sideways_motion;
  const auto poses = peer.map().getKeyPoses6D();
  const auto keys = peer.map().getKeyList();
  for (const auto key : scans.submapStates({keys.begin(), keys.end()})) {
    ++out.submap_states;
    out.submap_clouds += peer.map().getOwnerPlugin(key) == "liso_factor";
  }
  for (const auto key : keys) {
    if (peer.map().getOwnerPlugin(key) != "liso_factor") continue;
    out.t.push_back(poses->points[peer.map().getCloudIndex(key)].time - kStart);
    out.x.push_back(peer.graph().getPose(key).x());
    out.y.push_back(peer.graph().getPose(key).y());
    out.error.push_back(out.x.back() - drive.x(out.t.back()));
  }
  liso->deactivate();
  peer.plugins().clear();
  return out;
}

/// How the car moves in the LiDAR outage of a handoff, and until 2 s after it. Before it: rest, then kSpeed along x.
enum class Move
{
  kStops,  ///< brakes to a stop, and stands still when the scans return
  kSlowsDown,  ///< to 5 m/s, and drives on
  kTurns  ///< around a corner to the left, with the scans back in the middle of it
};

constexpr double kHandoffStart = 7.0;  // s, the outage
constexpr double kHandoffEnd = 19.0;
constexpr double kCornerRadius = 15.0;  // m

double handoffSpeed(Move move, double t)
{
  if (t < 2.0) return 0.0;
  if (t < 4.5) return 4.0 * (t - 2.0);
  const double braking = std::max(0.0, t - 9.0);
  if (move == Move::kStops) return std::max(0.0, kSpeed - 2.5 * braking);
  return std::max(5.0, kSpeed - 2.5 * braking);
}

double handoffDistance(Move move, double t)
{
  static std::map<Move, std::vector<double>> tables;  // every 0.01 s
  auto & table = tables[move];
  if (table.empty()) table.push_back(0.0);
  const auto n = static_cast<std::size_t>(std::max(0L, std::lround(t / 0.01)));
  while (table.size() <= n) {
    table.push_back(table.back() + 0.01 * handoffSpeed(move, 0.01 * static_cast<double>(table.size() - 1) + 0.005));
  }
  return table[n];
}

/// Where the corner begins: 1.5 s before the scans return.
double cornerStart()
{
  return handoffDistance(Move::kTurns, kHandoffEnd - 1.5);
}

gtsam::Pose3 handoffPose(Move move, double t)
{
  const double s = handoffDistance(move, t);
  if (move != Move::kTurns || s < cornerStart()) return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(s, 0, 0));
  const double yaw = std::min((s - cornerStart()) / kCornerRadius, M_PI / 2);
  const double beyond = s - cornerStart() - kCornerRadius * yaw;
  return gtsam::Pose3(
    gtsam::Rot3::Yaw(yaw),
    gtsam::Point3(cornerStart() + kCornerRadius * std::sin(yaw), kCornerRadius * (1.0 - std::cos(yaw)) + beyond, 0));
}

/// The street of scanFrom(), and the same one across it where the car turns, in the car's frame.
sensor_msgs::msg::PointCloud2::SharedPtr handoffScan(Move move, double t)
{
  const gtsam::Pose3 car = handoffPose(move, t);
  pcl::PointCloud<pcl::PointXYZ> all, near;
  pcl::fromROSMsg(*scanFrom(car.x(), 0.0), all);
  for (const auto & p : all) near.emplace_back(p.x + static_cast<float>(car.x()), p.y, p.z);
  if (move == Move::kTurns) {
    pcl::fromROSMsg(*scanFrom(car.y(), 0.0), all);
    const auto x = static_cast<float>(cornerStart() + kCornerRadius);
    for (const auto & p : all) near.emplace_back(x - p.y, p.x + static_cast<float>(car.y()), p.z);
  }
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (const auto & p : near) {
    const gtsam::Point3 q = car.transformTo(gtsam::Point3(p.x, p.y, p.z));
    if (q.norm() < 45.0) {
      cloud.emplace_back(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
    }
  }
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "lidar";
  msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + t) * 1e9)));
  return msg;
}

/// Camera-like: states every 0.5 s while the LiDAR is out, 0.6 s late, each measured from the one before it.
class Camera : public FactorPlugin
{
public:
  Camera(Move move, gtsam::Key * last_liso)
  : move_(move)
  , last_liso_(last_liso)
  {
    name_ = "camera";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult produceFactor(gtsam::Key key, double now) override
  {
    StampedFactorResult result;
    const double t = now - kStart - latency;
    if (t < first || t > until || t < last_ + 0.45) return result;
    const auto from = last_ > 0.0 ? key_ : *last_liso_;
    const double from_t = last_ > 0.0 ? last_ : liso_t;
    const gtsam::Pose3 motion = handoffPose(move_, from_t).between(handoffPose(move_, t));
    result.timestamp = kStart + t;
    result.values.insert(key, handoffPose(move_, t));
    result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      from, key, motion, gtsam::noiseModel::Isotropic::Sigma(6, 0.1)));
    key_ = key;
    last_ = t;
    return result;
  }

  double liso_t = 0.0;  ///< time of *last_liso
  double latency = 0.6;  ///< s
  double first = kHandoffStart + 0.45;  ///< the first state's time, at least
  double until = kHandoffEnd - 0.05;  ///< the last state's time, at most

private:
  Move move_;
  gtsam::Key * last_liso_;
  gtsam::Key key_ = 0;
  double last_ = 0.0;
};

/// GNSS-like: 1 m, with every state.
class HandoffGnss : public FactorPlugin
{
public:
  explicit HandoffGnss(Move move)
  : move_(move)
  {
    name_ = "gnss";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    StampedFactorResult result;
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key,
      handoffPose(move_, t - kStart),
      gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 9, 9, 9, 1, 1, 1).finished())));
    result.correction = true;
    return result;
  }

private:
  Move move_;
};

struct Handoff
{
  std::size_t restarts = 0;
  int liso_after = 0;  ///< LISO's states after the outage
  double worst_liso = 0.0;  ///< m, their position error
  double worst_camera = 0.0;  ///< m, of the camera's states
  double last_match = 0.0;  ///< s before the end
  double last_error = 0.0;  ///< m, of that match
  std::vector<double> x;  ///< all LISO states
  std::size_t ties = 0;  ///< by the SLAM loop
};

/// `lidar_late`: the scans arrive this much after their time, and the camera's states at once.
/// `heading_var`: LISO's, rad^2; 0 keeps the default
Handoff handoff(
  Move move,
  bool camera,
  bool gnss,
  double delay,
  double max_match_gap,
  double lidar_late = 0.0,
  double heading_var = 0.0)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.reacquire.gap", 1.0);
  options.append_parameter_override("liso_factor.reacquire.max_match_gap", max_match_gap);
  options.append_parameter_override("state_reorder_delay", delay);
  if (heading_var > 0.0) {
    options.append_parameter_override(
      "liso_factor.odom_pose_cov", std::vector<double>{0.01, 0.01, 0.005, 1e-6, 1e-6, heading_var});
  }
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
  node->get_parameter("frames.base_link", mount.header.frame_id);
  mount.transform.rotation.w = 1.0;
  for (const char * frame : {"lidar", "imu_link"}) {
    mount.child_frame_id = frame;
    tf.setTransform(mount, "test", true);
  }

  LockFreePose estimate;
  auto liso = std::make_shared<LisoFactor>();
  liso->initialize(
    "liso_factor",
    node,
    &tf,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
    &peer.map(),
    &estimate,
    &peer.state());
  liso->activate();
  gtsam::Key last_liso = 0;
  auto cam = std::make_shared<Camera>(move, &last_liso);
  if (lidar_late > 0.0) {
    cam->latency = 0.0;
    cam->first = kHandoffStart + 0.65;  // so that one falls between the first scan and its arrival
    cam->until = kHandoffEnd + lidar_late;
  }
  peer.plugins() = {liso};
  if (camera) peer.plugins().push_back(cam);
  if (gnss) peer.plugins().push_back(std::make_shared<HandoffGnss>(move));
  peer.begin();

  Handoff out;
  LisoFactorTestPeer scans{*liso};
  auto isLiso = [&](gtsam::Key key) { return peer.map().getOwnerPlugin(key) == "liso_factor"; };
  auto stampOf = [&](gtsam::Key key) {
    return peer.map().getKeyPoses6D()->points[peer.map().getCloudIndex(key)].time - kStart;
  };
  for (int i = 0; 0.1 * i <= kHandoffEnd + 3.0 + 1e-6; ++i) {
    const double t = 0.1 * i;
    for (int j = 9; j >= 0; --j) {
      const double ti = t - 0.01 * j;
      auto imu = std::make_shared<sensor_msgs::msg::Imu>();
      imu->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + ti) * 1e9)));
      imu->angular_velocity.z =
        handoffPose(move, ti - 0.01).rotation().between(handoffPose(move, ti).rotation()).yaw() / 0.01;
      imu->linear_acceleration.z = 9.81;
      scans.imu(imu);
    }
    const double seen = t - lidar_late;
    if (seen > -1e-6 && (seen < kHandoffStart + 1e-6 || seen > kHandoffEnd - 1e-6)) scans.scan(handoffScan(move, seen));
    peer.tick(kStart + t);
    if (t < kHandoffStart + 1.0) {
      for (const auto key : peer.map().getKeyList()) {
        if (isLiso(key)) last_liso = key;
      }
      if (last_liso != 0) cam->liso_t = stampOf(last_liso);
    }
  }
  out.restarts = scans.reacquisitions();
  out.ties = peer.ties();
  const double matched = scans.lastMatchTime() - kStart;
  out.last_match = kHandoffEnd + 3.0 - matched;
  out.last_error = (scans.lastMatch().translation() - handoffPose(move, matched).translation()).norm();
  for (const auto key : peer.map().getKeyList()) {
    const double t = stampOf(key);
    const gtsam::Pose3 pose = peer.graph().getPose(key);
    const double error = (pose.translation() - handoffPose(move, t).translation()).norm();
    if (!isLiso(key)) {
      out.worst_camera = std::max(out.worst_camera, error);
      continue;
    }
    out.x.push_back(pose.x());
    if (t < kHandoffEnd - 0.05) continue;
    ++out.liso_after;
    out.worst_liso = std::max(out.worst_liso, error);
  }
  liso->deactivate();
  peer.plugins().clear();
  return out;
}

class LisoReacquire : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(LisoReacquire, WrongMatchAfterALongGapIsNotUsed)
{
  // LISO dead-reckons 60 m, the car drove 40 m: one block less, where the street looks the same.
  const Drive drive{6.0, 40.0};
  const auto off = run(drive, {}), on = run(drive, {5.0});
  ASSERT_GT(off.t.size(), 8u);
  ASSERT_GT(on.t.size(), 8u);
  std::cout << "worst state error: " << off.worst() << " m without max_match_gap, " << on.worst() << " m with it\n";
  // The scene does what it is for: the wrong match is accepted, and bends the graph
  EXPECT_EQ(off.reacquisitions, 0u);
  EXPECT_GT(off.worst(), 4.0);

  EXPECT_EQ(on.reacquisitions, 1u);
  EXPECT_LT(on.worst(), 2.0);
}

TEST_F(LisoReacquire, WorksWithoutReacquireGap)
{
  const auto on = run({6.0, 40.0}, {5.0, 0.0});
  EXPECT_EQ(on.reacquisitions, 1u);
  EXPECT_LT(on.worst(), 2.0);
}

TEST_F(LisoReacquire, GapsUnderTheThresholdMatchAsBefore)
{
  for (const double gap : {0.5, 2.0, 4.8}) {
    const Drive drive{gap, kSpeed * gap};
    const auto off = run(drive, {}), on = run(drive, {5.0});
    ASSERT_GT(off.t.size(), 8u);
    EXPECT_EQ(on.reacquisitions, 0u) << gap;
    EXPECT_EQ(off.reacquisitions, 0u) << gap;
    ASSERT_EQ(off.t, on.t) << gap;
    for (std::size_t i = 0; i < off.x.size(); ++i) EXPECT_NEAR(off.x[i], on.x[i], 1e-9) << gap << " s, state " << i;
    EXPECT_LT(on.worst(), 0.5) << gap;
  }
}

TEST_F(LisoReacquire, CorrectionsReachLisoWhileItsNewestStateWaits)
{
  // The graph moves the states 1.5 m to the side. LISO's next match is in the moved street, so its own last
  // pose has to move too; with the delay its newest state is never in the graph yet when that happens.
  const Drive drive{0.0, 0.0, true};
  for (const double delay : {0.0, 0.5, 1.0}) {
    Options setup;
    setup.delay = delay;
    setup.shift = 1.5;
    const auto out = run(drive, setup);
    ASSERT_GT(out.t.size(), 6u) << delay;
    EXPECT_EQ(out.reacquisitions, 0u) << delay;
    std::cout << "delay " << delay << ": " << out.t.size() << " states, worst " << out.worst()
              << " m along the street, last " << out.y.back() << " m to the side at " << out.t.back()
              << " s, sideways motion measured " << out.worst_sideways_motion << " m\n";
    EXPECT_LT(out.worst(), 0.3) << delay;
    EXPECT_NEAR(out.y.back(), 1.5, 0.1) << delay;
    // LISO measures the motion of the car, never the graph's correction
    EXPECT_LT(out.worst_sideways_motion, 0.1) << delay;
  }
}

TEST_F(LisoReacquire, ComesBackWhileAnotherPluginMakesStatesAndTheGraphIsCorrected)
{
  // In the gap the other plugin goes on making states, and GNSS corrects the graph with every one of them. The newest
  // state is then never LISO's. Its submap radius is 40 m: the gaps end near the last LiDAR state and far from it.
  // The car starts at rest, so that with the delay LISO has a submap before it drives.
  for (const double gap : {2.0, 6.0, 15.0}) {
    for (const double max_match_gap : {0.0, 5.0}) {
      for (const double delay : {0.0, 0.5}) {
        Options setup;
        setup.max_match_gap = max_match_gap;
        setup.delay = delay;
        setup.cloudless = true;
        setup.shift = 1e-3;  // corrections, but none that matters
        const Drive drive{gap, kSpeed * gap, true};
        const auto out = run(drive, setup);
        const auto back =
          std::count_if(out.t.begin(), out.t.end(), [&](double t) { return t > drive.gapStart() + gap - 1e-6; });
        std::cout << "gap " << gap << " s, max_match_gap " << max_match_gap << ", delay " << delay << ": " << back
                  << " LISO states after it, " << out.reacquisitions << " restarts, worst " << out.worst() << " m\n";
        EXPECT_GE(back, 4) << gap << " " << max_match_gap << " " << delay;
        // It starts over when max_match_gap says so, and after 150 m in any case: no scan reaches the old submap
        const bool starts_over = gap > 10.0 || (max_match_gap > 0.0 && gap > max_match_gap);
        EXPECT_EQ(out.reacquisitions, starts_over ? 1u : 0u) << gap << " " << max_match_gap << " " << delay;
        EXPECT_LT(out.worst(), 0.5) << gap << " " << max_match_gap << " " << delay;
      }
    }
  }
}

TEST_F(LisoReacquire, StartsOverFromAnOlderStateWhenTheNewestIsLaterThanTheScan)
{
  // The scans are 0.3 s late: when the first one after the outage arrives, the camera has made a state after it
  for (const auto move : {Move::kStops, Move::kSlowsDown}) {
    const auto out = handoff(move, true, false, 0.0, 5.0, 0.3);
    std::cout << out.restarts << " restarts, " << out.liso_after << " LISO states after it, worst " << out.worst_liso
              << " m, last match " << out.last_error << " m off\n";
    EXPECT_EQ(out.restarts, 1u);
    EXPECT_EQ(out.ties, 0u);  // linked to the camera's state
    EXPECT_GE(out.liso_after, 1);
    EXPECT_LT(out.worst_liso, 0.3);
    EXPECT_LT(out.last_error, 0.3);
  }
}

/// Another plugin's states at given times on the street, held there. At 10 m/s, `ahead` m in front of the car.
class Scripted : public FactorPlugin
{
public:
  Scripted(std::vector<double> stamps, double ahead)
  : stamps_(std::move(stamps))
  , ahead_(ahead)
  {
    name_ = "scripted";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult produceFactor(gtsam::Key key, double now) override
  {
    StampedFactorResult result;
    if (next_ == stamps_.size() || *std::max_element(stamps_.begin(), stamps_.begin() + next_ + 1) > now - kStart) {
      return result;
    }
    const double t = stamps_[next_++];
    const gtsam::Pose3 pose(gtsam::Rot3(), gtsam::Point3(kSpeed * t + ahead_, 0, 0));
    result.timestamp = kStart + t;
    result.values.insert(key, pose);
    result.factors.push_back(
      gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(key, pose, gtsam::noiseModel::Isotropic::Sigma(6, 0.01)));
    return result;
  }

private:
  std::vector<double> stamps_;
  double ahead_;
  std::size_t next_ = 0;
};

/// LISO and Scripted on the street at 10 m/s, without an IMU.
struct TwoCreators
{
  TwoCreators(std::vector<double> stamps, double ahead, double max_match_gap)
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("liso_factor.lidar_frame", "lidar");
    options.append_parameter_override("liso_factor.num_threads", 1);
    options.append_parameter_override("liso_factor.reacquire.gap", 1.0);
    options.append_parameter_override("liso_factor.reacquire.max_match_gap", max_match_gap);
    node = std::make_shared<EidosNode>(options);
    node->configure();
    tf = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped mount;
    node->get_parameter("frames.base_link", mount.header.frame_id);
    mount.child_frame_id = "lidar";
    mount.transform.rotation.w = 1.0;
    tf->setTransform(mount, "test", true);
    EidosNodeTestPeer peer{*node};
    liso = std::make_shared<LisoFactor>();
    liso->initialize(
      "liso_factor",
      node,
      tf.get(),
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
      &peer.map(),
      &estimate,
      &peer.state());
    liso->activate();
    peer.plugins() = {liso, std::make_shared<Scripted>(std::move(stamps), ahead)};
    peer.begin();
  }

  ~TwoCreators()
  {
    liso->deactivate();
    EidosNodeTestPeer{*node}.plugins().clear();
  }

  /// Ticks every 0.1 s, with a scan each time if `scans`.
  void drive(double from, double to, bool scans)
  {
    for (int i = static_cast<int>(std::lround(from * 10)); i <= std::lround(to * 10); ++i) {
      if (scans) LisoFactorTestPeer{*liso}.scan(scanFrom(kSpeed * 0.1 * i, kStart + 0.1 * i));
      EidosNodeTestPeer{*node}.tick(kStart + 0.1 * i);
    }
  }

  std::shared_ptr<EidosNode> node;
  std::unique_ptr<tf2_ros::Buffer> tf;
  LockFreePose estimate;
  std::shared_ptr<LisoFactor> liso;
};

TEST_F(LisoReacquire, TheOtherPluginsStatesAreTakenByTimeAndForgottenWithTheTracking)
{
  TwoCreators car({1.0, 1.5, 1.2, 2.0, 1.8}, 0.0, 0.0);  // some of them late
  car.drive(0.1, 2.5, false);
  LisoFactorTestPeer peer{*car.liso};
  EXPECT_EQ(
    peer.startStamps(), (std::vector<double>{kStart + 2.0, kStart + 1.8, kStart + 1.5, kStart + 1.2, kStart + 1.0}));
  EidosNodeTestPeer{*car.node}.begin();
  EXPECT_TRUE(peer.nothingToStartFrom());
}

TEST_F(LisoReacquire, AMatchFromTheOtherPluginsStateKeepsItsSpeed)
{
  // The graph is 1 m ahead of the street, and the scan matches 1 m behind the guess: that says nothing about the speed
  TwoCreators car({3.3, 3.8, 4.3, 4.8}, 1.0, 0.0);
  car.drive(0.0, 3.0, true);
  car.drive(3.1, 4.9, false);
  LisoFactorTestPeer peer{*car.liso};
  peer.scan(scanFrom(kSpeed * 5.0, kStart + 5.0));
  EXPECT_EQ(peer.reacquisitions(), 0u);
  EXPECT_NEAR(peer.lastMatchTime(), kStart + 5.0, 1e-6);
  ASSERT_TRUE(peer.speed());
  EXPECT_NEAR(*peer.speed(), kSpeed, 0.1);
}

TEST_F(LisoReacquire, StartingOverFromTheOtherPluginGivesASpeedToALisoWithout)
{
  // One scan only before the outage, so LISO has not seen the car move
  TwoCreators car({1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5}, 0.0, 3.0);
  car.drive(0.0, 0.0, true);
  car.drive(0.1, 4.6, false);
  LisoFactorTestPeer peer{*car.liso};
  EXPECT_FALSE(peer.speed());
  peer.scan(scanFrom(kSpeed * 4.7, kStart + 4.7));
  EXPECT_EQ(peer.reacquisitions(), 1u);
  ASSERT_TRUE(peer.speed());
  EXPECT_NEAR(*peer.speed(), kSpeed, 0.1);
}

class LisoHandoff : public LisoReacquire, public ::testing::WithParamInterface<Move>
{};

TEST_P(LisoHandoff, StartsOverWhereTheOtherPluginIs)
{
  for (const bool gnss : {false, true}) {
    for (const double delay : {0.0, 0.5}) {
      for (const double max_match_gap : {0.0, 5.0}) {
        const auto out = handoff(GetParam(), true, gnss, delay, max_match_gap);
        std::cout << "gnss " << gnss << ", delay " << delay << ", max_match_gap " << max_match_gap << ": "
                  << out.restarts << " restarts, " << out.liso_after << " LISO states after it, worst "
                  << out.worst_liso << " m, last match " << out.last_error << " m off; worst camera state "
                  << out.worst_camera << " m\n";
        // Without max_match_gap the first scan may match the edge of the old submap, over which the next ones can
        // slide by up to max_correspondence_distance
        const double limit = max_match_gap > 0.0 ? 0.1 : 3.0;
        EXPECT_LE(out.restarts, 1u);
        if (max_match_gap > 0.0) {
          EXPECT_EQ(out.restarts, 1u);
        }
        EXPECT_EQ(out.ties, 0u);  // the restart is linked to the other plugin's state
        EXPECT_GE(out.liso_after, 1);
        EXPECT_LT(out.worst_liso, limit);
        EXPECT_LT(out.worst_camera, 0.3);
        EXPECT_LT(out.last_match, 0.25);  // it goes on matching
        EXPECT_LT(out.last_error, limit);
      }
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  Move, LisoHandoff, ::testing::Values(Move::kStops, Move::kSlowsDown, Move::kTurns), [](const auto & info) {
    return std::string(info.param == Move::kStops ? "Stops" : info.param == Move::kSlowsDown ? "SlowsDown" : "Turns");
  });

TEST_F(LisoReacquire, WithoutAnotherPluginStartsOverAsBefore)
{
  // Written down with the code from before LISO could start over from another plugin's state, and with the heading
  // variance of that time
  const auto out = handoff(Move::kSlowsDown, false, false, 0.0, 5.0, 0.0, 1e-3);
  const std::vector<double> before{
    0.0,
    5.11974676326,
    10.5797617232,
    16.4995845136,
    22.4994241514,
    28.4992455205,
    34.4991161135,
    157.492327677,
    162.992095329,
    168.491979472};
  EXPECT_EQ(out.restarts, 1u);
  EXPECT_EQ(out.ties, 1u);  // no IMU factor here
  ASSERT_EQ(out.x.size(), before.size());
  std::cout.precision(12);
  for (std::size_t i = 0; i < before.size(); ++i) {
    EXPECT_NEAR(out.x[i], before[i], 1e-6) << i;
    std::cout << out.x[i] << " ";
  }
  std::cout << "\n";
}

TEST_F(LisoReacquire, OtherPluginsStatesDoNotUseUpTheSubmap)
{
  Options setup;
  setup.cloudless = true;
  const auto out = run({0.05, 0.05 * kSpeed}, setup);
  EXPECT_EQ(out.submap_states, 4u);  // max_submap_states
  EXPECT_EQ(out.submap_clouds, 4u);
  EXPECT_LT(out.worst(), 0.5);
}

}  // namespace
}  // namespace eidos
