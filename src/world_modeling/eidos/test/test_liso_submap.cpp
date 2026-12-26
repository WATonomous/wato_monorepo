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

// The LISO plugin in the SLAM loop when another plugin makes the states during a LiDAR outage, as the camera
// does: LISO has to come back when the scans do.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <random>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/imu_factor.hpp"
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

  std::size_t reacquisitions() const
  {
    return liso.reacquisitions_;
  }

  small_gicp::PointCloud::Ptr submap() const
  {
    return liso.cached_submap_;
  }

  void imu(const sensor_msgs::msg::Imu::SharedPtr & msg)
  {
    liso.imuCallback(msg);
  }

  std::size_t imuSamples() const
  {
    return liso.imu_buffer_.size();
  }

  double imuSeconds() const
  {
    return liso.imu_buffer_.back().t - liso.imu_buffer_.front().t;
  }

  gtsam::Pose3 predict(double t0, double t1, double speed) const
  {
    return liso.predictMotion(t0, t1, speed).delta;
  }

  void localizeAt(double x)
  {
    liso.rebuildSubmapAtPosition(Eigen::Vector3f(static_cast<float>(x), 0.0f, 0.0f));
  }
};

/// Samples without a subscription.
struct ImuFactorTestPeer
{
  ImuFactor & factor;

  void imu(const sensor_msgs::msg::Imu::SharedPtr & msg)
  {
    factor.imuCallback(msg);
  }
};

namespace
{

constexpr double kStart = 1000.0;  // stamps are not near zero
constexpr double kSpeed = 10.0;  // m/s
constexpr double kPeriod = 20.0;  // m, the street looks the same again after this
constexpr double kOutage = 3.0;  // s since the start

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

/// GNSS-like: a position with every state, reported as a correction of the graph.
class Gnss : public FactorPlugin
{
public:
  Gnss()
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
      gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(kSpeed * (t - kStart), 0, 0)),
      gtsam::noiseModel::Isotropic::Sigma(6, 0.1)));
    result.correction = true;
    return result;
  }
};

/// Camera-like: makes the states, without a LiDAR cloud, while the LiDAR is out.
class Camera : public FactorPlugin
{
public:
  explicit Camera(double outage)
  : outage_(outage)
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
    const double t = now - kStart;
    if (t < kOutage + 0.5 || t > kOutage + outage_ - 0.05 || now - last_ < 0.45) return result;
    last_ = now;
    result.timestamp = now;
    result.values.insert(key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(kSpeed * t, 0, 0)));
    return result;
  }

private:
  double outage_;
  double last_ = 0.0;
};

struct Outcome
{
  int camera = 0;  ///< states made by the camera
  int liso_after = 0;  ///< states made by LISO after the outage
  double worst = 0.0;  ///< position error of those, along the street
  std::size_t reacquisitions = 0;
  bool submap_followed = false;  ///< the submap was rebuilt while only the camera made states
  bool localized = false;  ///< a submap was built for a place where the nearest states are the camera's
};

/// Scans at 10 Hz for 3 s, `outage` s without, then 3 s more. `lose_clouds`: LISO's clouds are empty by then.
Outcome run(double outage, bool lose_clouds = false)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.reacquire.gap", 1.0);
  options.append_parameter_override("liso_factor.max_submap_states", 3);
  options.append_parameter_override("liso_factor.submap_radius", 10.0);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
  node->get_parameter("frames.base_link", mount.header.frame_id);
  mount.child_frame_id = "lidar";
  mount.transform.rotation.w = 1.0;
  tf.setTransform(mount, "test", true);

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
  peer.plugins() = {liso, std::make_shared<Camera>(outage), std::make_shared<Gnss>()};
  peer.begin();

  Outcome out;
  LisoFactorTestPeer scans{*liso};
  small_gicp::PointCloud::Ptr before;
  const double end = kOutage + outage;
  for (int i = 0; 0.1 * i <= end + 3.0; ++i) {
    const double t = 0.1 * i;
    const bool out_now = t > kOutage + 0.05 && t < end - 0.05;
    if (!out_now) scans.scan(scanFrom(kSpeed * t, kStart + t));
    if (lose_clouds && std::abs(t - kOutage - 0.2) < 0.01) {
      for (const auto key : peer.map().getKeyList()) {
        peer.map().store(key, "liso_factor/gicp_cloud", std::make_shared<small_gicp::PointCloud>());
      }
    }
    peer.tick(kStart + t);
    // From here on no LiDAR state is within submap_radius of the car
    if (std::abs(t - kOutage - 1.2) < 0.01) before = scans.submap();
    if (std::abs(t - end + 0.1) < 0.01) out.submap_followed = scans.submap() != before;
  }
  out.reacquisitions = scans.reacquisitions();

  const auto poses = peer.map().getKeyPoses6D();
  for (const auto key : peer.map().getKeyList()) {
    const double t = poses->points[peer.map().getCloudIndex(key)].time - kStart;
    out.camera += peer.map().getOwnerPlugin(key) == "camera";
    if (peer.map().getOwnerPlugin(key) != "liso_factor" || t < end - 0.05) continue;
    ++out.liso_after;
    out.worst = std::max(out.worst, std::abs(peer.graph().getPose(key).x() - kSpeed * t));
  }
  before = scans.submap();
  scans.localizeAt(kSpeed * kOutage + 8.0);
  out.localized = scans.submap() != before;
  liso->deactivate();
  peer.plugins().clear();
  return out;
}

/// What the car does in an outage: forward acceleration (m/s^2) and yaw rate (rad/s) at a time since it began.
struct Motion
{
  double accel = 0.0;
  double yaw_rate = 0.0;
};

struct Restart
{
  std::size_t reacquisitions = 0;
  gtsam::Pose3 estimate;  ///< of the first scan after the outage
  gtsam::Pose3 truth;
  bool added = false;  ///< the scan became a state at once
  std::size_t links = 0;  ///< pose links that LISO gave the new state
  std::size_t imu_factors = 0;  ///< that reach it
  std::size_t ties = 0;  ///< by the SLAM loop, in the whole run
  double worst_tilt = 0.0;  ///< rad, roll and pitch of LISO's states after the outage
  double imu_seconds = 0.0;  ///< of IMU samples kept once the scans match again
};

/// Drives for 3 s with scans, then `outage` s with the IMU alone, then scans again. No other plugin makes states.
/// The ImuFactor plugin next to LISO.
enum class ImuPlugin
{
  kNone,
  kWorks,
  kLosesSamples  ///< for 3 s in the outage, so that it starts a new chain
};

/// LISO, counting the pose links of its newest state.
class CountedLiso : public LisoFactor
{
public:
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override
  {
    auto result = LisoFactor::produceFactor(key, timestamp);
    if (result.timestamp) links = result.factors.size();
    return result;
  }

  std::size_t links = 0;
};

/// ImuFactor, counting the IMU factors of the newest state.
class CountedImu : public ImuFactor
{
public:
  StampedFactorResult latchFactor(gtsam::Key key, double timestamp) override
  {
    auto result = ImuFactor::latchFactor(key, timestamp);
    count = 0;
    for (const auto & f : result.factors) count += dynamic_cast<const gtsam::CombinedImuFactor *>(f.get()) != nullptr;
    return result;
  }

  std::size_t count = 0;
};

/// GNSS: a position (1 m, `noise`: its error) with every state, no orientation.
class PositionOnly : public FactorPlugin
{
public:
  explicit PositionOnly(const gtsam::Pose3 & after)
  : after_(after)
  {
    name_ = "position";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double timestamp) override
  {
    StampedFactorResult result;
    const double t = timestamp - kStart;
    const gtsam::Point3 at = t <= kOutage + 0.01 ? gtsam::Point3(kSpeed * t, 0, 0)
                                                 : after_.transformFrom(gtsam::Point3(speed * (t - end), 0, 0));
    std::normal_distribution<double> error(0.0, noise);
    const gtsam::Point3 off(error(random_), error(random_), error(random_));
    result.factors.push_back(
      gtsam::make_shared<gtsam::GPSFactor>(key, at + off, gtsam::noiseModel::Isotropic::Sigma(3, 1.0)));
    return result;
  }

  double noise = 1e-9;  ///< m

  double end = 0.0;  ///< of the outage
  double speed = 0.0;  ///< after it

private:
  std::mt19937 random_{3};
  const gtsam::Pose3 & after_;
};

/// Camera-like: measured states every 0.5 s in the first `until` seconds of the outage, then none any more.
class ShortCamera : public FactorPlugin
{
public:
  ShortCamera(const gtsam::Pose3 & truth, double until)
  : truth_(truth)
  , until_(until)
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
    if (now < kStart + kOutage + 0.1 || now > kStart + kOutage + until_ + 0.01) return result;
    result.timestamp = now;
    result.values.insert(key, truth_);
    result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      last_, key, last_pose_.between(truth_), gtsam::noiseModel::Isotropic::Sigma(6, 0.1)));
    own_ = key;
    return result;
  }

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    if (t > kStart + kOutage + until_ + 0.01) return {};
    last_ = key;
    last_pose_ = key == own_ ? truth_ : gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(kSpeed * (t - kStart), 0, 0));
    return {};
  }

private:
  const gtsam::Pose3 & truth_;
  double until_;
  gtsam::Key last_ = 0;
  gtsam::Key own_ = 0;
  gtsam::Pose3 last_pose_;
};

/// `camera_until`: s into the outage in which a camera makes states. LISO then has no use of the acceleration, so
/// it does not notice when the speed changes later.
Restart restartAfter(
  double outage,
  const std::function<Motion(double)> & drive,
  ImuPlugin with_imu = ImuPlugin::kNone,
  bool gnss = false,
  double camera_until = 0.0,
  double gnss_noise = 0.0,
  double after = 0.4)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.initialization.warmup_samples", 10);
  options.append_parameter_override("liso_factor.reacquire.max_match_gap", 3.0);  // the street repeats
  options.append_parameter_override("imu_factor.initialization.warmup_samples", 10);
  // The drive begins at full speed, which an IMU cannot tell from standing still
  options.append_parameter_override("imu_factor.prior.velocity_sigma_stationary", 20.0);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
  node->get_parameter("frames.base_link", mount.header.frame_id);
  mount.transform.rotation.w = 1.0;
  for (const auto * frame : {"lidar", "imu_link"}) {
    mount.child_frame_id = frame;
    tf.setTransform(mount, "test", true);
  }

  LockFreePose estimate;
  auto liso = std::make_shared<CountedLiso>();
  liso->initialize(
    "liso_factor",
    node,
    &tf,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
    &peer.map(),
    &estimate,
    &peer.state());
  liso->activate();
  peer.plugins() = {liso};
  LisoFactorTestPeer peek{*liso};
  Restart out;
  auto imu_factor = std::make_shared<CountedImu>();
  if (with_imu != ImuPlugin::kNone) {
    imu_factor->initialize("imu_factor", node, &tf, nullptr, &peer.map(), &estimate, &peer.state());
    imu_factor->activate();
    peer.plugins().push_back(imu_factor);
  }
  auto position = std::make_shared<PositionOnly>(out.truth);
  if (gnss_noise > 0.0) position->noise = gnss_noise;
  if (gnss) peer.plugins().push_back(position);
  gtsam::Pose3 at;  // the car in the outage
  if (camera_until > 0.0) peer.plugins().push_back(std::make_shared<ShortCamera>(at, camera_until));

  // The IMU as on the car: without gravity, with an orientation
  double speed = kSpeed;
  auto imu = [&](double t, const Motion & motion) {
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + t) * 1e9)));
    msg->orientation.w = 1.0;
    msg->linear_acceleration.x = motion.accel;
    msg->linear_acceleration.z = camera_until > 0.0 ? 9.80511 : 0.0;
    msg->angular_velocity.z = motion.yaw_rate;
    peek.imu(msg);
    if (with_imu == ImuPlugin::kNone) return;
    if (with_imu == ImuPlugin::kLosesSamples && t > kOutage + 10.0 && t < kOutage + 13.0) return;
    // What an accelerometer reads: with gravity, and with the turn
    auto raw = std::make_shared<sensor_msgs::msg::Imu>(*msg);
    raw->linear_acceleration.y = speed * motion.yaw_rate;
    raw->linear_acceleration.z = 9.80511;
    ImuFactorTestPeer{*imu_factor}.imu(raw);
  };
  constexpr int kRate = 20;  // Hz
  for (int i = -40; i <= 0; ++i) imu(static_cast<double>(i) / kRate, {});
  peer.begin();

  for (int i = 1; i <= kOutage * kRate; ++i) {
    const double t = static_cast<double>(i) / kRate;
    imu(t, {});
    if (i % 2 != 0) continue;
    peek.scan(scanFrom(kSpeed * t, kStart + t));
    peer.tick(kStart + t);
  }

  // Finer than the IMU: this is the drive itself
  double x = kSpeed * kOutage;
  double y = 0.0;
  double yaw = 0.0;
  for (int i = 1; i <= outage * kRate; ++i) {
    const double since = static_cast<double>(i) / kRate;
    const Motion motion = drive(since);
    constexpr int kSteps = 10;
    constexpr double kDt = 1.0 / (kRate * kSteps);
    for (int k = 0; k < kSteps; ++k) {
      x += speed * kDt * std::cos(yaw);
      y += speed * kDt * std::sin(yaw);
      yaw += motion.yaw_rate * kDt;
      speed += motion.accel * kDt;
    }
    imu(kOutage + since, motion);
    if (since <= camera_until + 0.01 && i % (kRate / 2) == 0) {
      at = gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0.0));
      peer.tick(kStart + kOutage + since);
    }
  }
  out.truth = gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0.0));

  const double end = kOutage + outage;
  position->end = end;
  position->speed = speed;
  const std::size_t states = peer.map().getKeyList().size();
  peek.scan(scanFrom(0.0, kStart + end));
  peer.tick(kStart + end);
  out.reacquisitions = peek.reacquisitions();
  if (out.reacquisitions == 1 && peer.map().getKeyList().size() == states + 1) {
    out.estimate = peer.graph().getPose(peer.map().getKeyList().back());
    out.added = true;
    out.links = liso->links;
    out.imu_factors = imu_factor->count;
  }
  for (int i = 1; i <= std::lround(after * 10.0); ++i) {
    imu(end + 0.1 * i, {});
    peek.scan(scanFrom(speed * 0.1 * i, kStart + end + 0.1 * i));
    peer.tick(kStart + end + 0.1 * i);
  }
  imu(end + after + 0.1, {});
  for (const auto key : peer.map().getKeyList()) {
    if (peer.map().getKeyPoses6D()->points[peer.map().getCloudIndex(key)].time < kStart + end - 0.05) continue;
    const auto rotation = peer.graph().getPose(key).rotation();
    out.worst_tilt = std::max(out.worst_tilt, std::hypot(rotation.roll(), rotation.pitch()));
  }
  out.imu_seconds = peek.imuSeconds();
  out.ties = peer.ties();
  liso->deactivate();
  if (with_imu != ImuPlugin::kNone) imu_factor->deactivate();
  peer.plugins().clear();
  return out;
}

double headingError(const Restart & r)
{
  return std::abs(r.truth.rotation().between(r.estimate.rotation()).yaw());
}

double positionError(const Restart & r)
{
  return (r.truth.translation() - r.estimate.translation()).norm();
}

class LisoSubmap : public ::testing::Test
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

TEST_F(LisoSubmap, NearTheLastLidarStateLisoMatchesItAgain)
{
  const auto out = run(2.0);  // 20 m
  EXPECT_GT(out.camera, 2);
  EXPECT_TRUE(out.submap_followed);
  EXPECT_GT(out.liso_after, 3);
  EXPECT_EQ(out.reacquisitions, 0u);
  EXPECT_LT(out.worst, 0.5);
}

TEST_F(LisoSubmap, FarFromTheLastLidarStateLisoStartsOver)
{
  const auto out = run(12.0);  // 120 m: nothing in the scan is in the submap, but the street looks the same
  EXPECT_GT(out.camera, 20);
  EXPECT_TRUE(out.submap_followed);
  EXPECT_GT(out.liso_after, 3);
  EXPECT_EQ(out.reacquisitions, 1u);
  EXPECT_LT(out.worst, 0.5);
}

TEST_F(LisoSubmap, ARebuildWithoutCloudsDoesNotBlockLiso)
{
  for (const double outage : {2.0, 12.0}) {
    const auto out = run(outage, true);
    EXPECT_FALSE(out.submap_followed) << outage;  // there was nothing to rebuild it from
    EXPECT_GT(out.liso_after, 3) << outage;
    EXPECT_EQ(out.reacquisitions, outage > 5.0 ? 1u : 0u) << outage;
    EXPECT_LT(out.worst, 0.5) << outage;
  }
}

TEST_F(LisoSubmap, LocalizingUsesTheNearestStatesWithACloud)
{
  EXPECT_TRUE(run(12.0).localized);
}

TEST_F(LisoSubmap, ATurnEarlyInALongOutageIsInTheGuess)
{
  // 100 s, with a turn by 150 deg in the first 20 s
  const auto out =
    restartAfter(100.0, [](double t) { return Motion{0.0, t > 5.0 && t <= 20.0 ? 150.0 / 15.0 * M_PI / 180.0 : 0.0}; });
  ASSERT_EQ(out.reacquisitions, 1u);
  ASSERT_TRUE(out.added);
  EXPECT_LT(headingError(out), 0.01);
  EXPECT_LT(positionError(out), 10.0);  // after 1000 m of driving
  EXPECT_LT(out.imu_seconds, 1.0);  // older samples are dropped once a scan matches
}

TEST_F(LisoSubmap, AStopEarlyInALongOutageIsInTheGuess)
{
  // Brakes for 5 s, stands for 30 s, drives off again and turns
  const auto out = restartAfter(100.0, [](double t) {
    if (t <= 5.0) return Motion{-kSpeed / 5.0, 0.0};
    if (t <= 35.0) return Motion{};
    if (t <= 40.0) return Motion{kSpeed / 5.0, 0.0};
    return Motion{0.0, t <= 55.0 ? 0.1 : 0.0};
  });
  ASSERT_EQ(out.reacquisitions, 1u);
  ASSERT_TRUE(out.added);
  EXPECT_LT(headingError(out), 0.01);
  EXPECT_LT(positionError(out), 10.0);  // after 650 m of driving
}

TEST_F(LisoSubmap, TheImuBufferReachesBack300Seconds)
{
  const auto turn = [](double t) { return Motion{0.0, t <= 15.0 ? 0.2 : 0.0}; };
  EXPECT_LT(headingError(restartAfter(290.0, turn)), 0.01);
  EXPECT_GT(headingError(restartAfter(330.0, turn)), 0.1);  // the turn is gone, which is why LISO claims nothing
}

TEST_F(LisoSubmap, AfterAShortGapLisoKeepsItsLink)
{
  // Without an ImuFactor it is all that holds the heading, GNSS gives none
  for (const auto imu : {ImuPlugin::kNone, ImuPlugin::kWorks}) {
    const auto out = restartAfter(4.9, [](double) { return Motion{}; }, imu, true);
    ASSERT_EQ(out.reacquisitions, 1u);
    ASSERT_TRUE(out.added);
    EXPECT_EQ(out.links, 1u);
    EXPECT_EQ(out.ties, 0u);
    EXPECT_LT(headingError(out), 0.01);
  }
}

TEST_F(LisoSubmap, AcrossALongerGapLisoAddsNoLink)
{
  const auto straight = [](double) { return Motion{}; };
  const auto alone = restartAfter(5.2, straight, ImuPlugin::kNone, true);
  ASSERT_EQ(alone.reacquisitions, 1u);
  EXPECT_EQ(alone.links, 0u);
  EXPECT_EQ(alone.ties, 1u);
  const auto with_imu = restartAfter(5.2, straight, ImuPlugin::kWorks, true);
  ASSERT_EQ(with_imu.reacquisitions, 1u);
  EXPECT_EQ(with_imu.links, 0u);
  EXPECT_EQ(with_imu.imu_factors, 1u);
  EXPECT_EQ(with_imu.ties, 0u);
}

TEST_F(LisoSubmap, AfterAnOutageTheImuFactorOrATieHoldsTheNewState)
{
  // 60 s: a turn, then braking to half the speed
  const auto drive = [](double t) {
    if (t > 5.0 && t <= 15.0) return Motion{0.0, 0.1};
    return Motion{t > 30.0 && t <= 35.0 ? -1.0 : 0.0, 0.0};
  };
  for (const bool gnss : {false, true}) {
    for (const auto imu : {ImuPlugin::kWorks, ImuPlugin::kNone, ImuPlugin::kLosesSamples}) {
      const auto out = restartAfter(60.0, drive, imu, gnss);
      std::cout << "gnss " << gnss << ", imu " << static_cast<int>(imu) << ": links " << out.links << ", IMU factors "
                << out.imu_factors << ", ties " << out.ties << ", " << positionError(out) << " m, " << headingError(out)
                << " rad off\n";
      const bool bridged = imu == ImuPlugin::kWorks;
      ASSERT_EQ(out.reacquisitions, 1u);
      ASSERT_TRUE(out.added);
      EXPECT_EQ(out.links, 0u);
      EXPECT_EQ(out.imu_factors, bridged ? 1u : 0u);
      EXPECT_EQ(out.ties, bridged ? 0u : 1u);
      EXPECT_LT(headingError(out), 0.02);
      EXPECT_LT(positionError(out), 10.0);  // after 450 m of driving
    }
  }
}

TEST_F(LisoSubmap, ACameraThatDiedEarlyInTheOutageGetsNoLink)
{
  // The camera makes states for 2.5 s, then the car brakes from 10 to 4 m/s, which only the IMU factor sees
  const auto drive = [](double t) { return Motion{t > 5.0 && t <= 8.0 ? -2.0 : 0.0, 0.0}; };
  for (const double outage : {7.0, 30.0}) {
    const auto out = restartAfter(outage, drive, ImuPlugin::kWorks, false, 2.5);
    std::cout << outage << " s: links " << out.links << ", IMU factors " << out.imu_factors << ", ties " << out.ties
              << ", " << positionError(out) << " m\n";
    ASSERT_EQ(out.reacquisitions, 1u);
    ASSERT_TRUE(out.added);
    EXPECT_EQ(out.links, outage < 7.5 ? 1u : 0u);  // 4.5 s after the camera's last state, or 27.5 s
    EXPECT_EQ(out.imu_factors, 1u);
    EXPECT_EQ(out.ties, 0u);
    EXPECT_LT(positionError(out), 2.0);
  }
  // While the camera lives, LISO is linked to its newest state however long the outage was
  const auto alive = restartAfter(30.0, drive, ImuPlugin::kWorks, false, 29.0);
  ASSERT_EQ(alive.reacquisitions, 1u);
  EXPECT_EQ(alive.links, 1u);
  EXPECT_LT(positionError(alive), 2.0);
}

TEST_F(LisoSubmap, WithGnssAloneTheTieKeepsTheCarLevel)
{
  // On a straight road GNSS positions do not hold roll. Without an ImuFactor only the tie does.
  const auto out = restartAfter(6.0, [](double) { return Motion{}; }, ImuPlugin::kNone, true, 0.0, 1.4, 15.0);
  std::cout << "worst roll and pitch " << out.worst_tilt * 180.0 / M_PI << " deg\n";
  EXPECT_EQ(out.links, 0u);
  EXPECT_EQ(out.ties, 1u);
  EXPECT_LT(out.worst_tilt, 5.0 * M_PI / 180.0);
}

/// LISO alone at 10 m/s, turning by kYawRate for the gyro (the scans do not show it), IMU samples at 100 Hz.
struct ImuDelivery
{
  static constexpr double kYawRate = 0.1;  // rad/s

  ImuDelivery()
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("liso_factor.lidar_frame", "lidar");
    options.append_parameter_override("liso_factor.num_threads", 1);
    node = std::make_shared<EidosNode>(options);
    node->configure();
    tf = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped mount;
    node->get_parameter("frames.base_link", mount.header.frame_id);
    mount.transform.rotation.w = 1.0;
    for (const auto * frame : {"lidar", "imu_link"}) {
      mount.child_frame_id = frame;
      tf->setTransform(mount, "test", true);
    }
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
    peer.plugins() = {liso};
  }

  ~ImuDelivery()
  {
    liso->deactivate();
    EidosNodeTestPeer{*node}.plugins().clear();
  }

  void begin()
  {
    EidosNodeTestPeer{*node}.begin();
  }

  void imu(double t)
  {
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + t) * 1e9)));
    msg->orientation.w = 1.0;
    msg->angular_velocity.z = kYawRate;
    LisoFactorTestPeer{*liso}.imu(msg);
  }

  void scan(double t, double x)
  {
    LisoFactorTestPeer{*liso}.scan(scanFrom(x, kStart + t));
    EidosNodeTestPeer{*node}.tick(kStart + t);
  }

  double turnSeen(double from, double to) const
  {
    return LisoFactorTestPeer{*liso}.predict(kStart + from, kStart + to, 0.0).rotation().yaw();
  }

  std::shared_ptr<EidosNode> node;
  std::unique_ptr<tf2_ros::Buffer> tf;
  LockFreePose estimate;
  std::shared_ptr<LisoFactor> liso;
};

TEST_F(LisoSubmap, ImuSamplesOlderThanTheLastMatchDoNotEmptyTheBuffer)
{
  // Every sample arrives 30 ms after the scan of the same time, which is matched by then
  constexpr double kLate = 0.03;
  ImuDelivery car;
  for (int i = -100; i <= 0; ++i) car.imu(0.01 * i - kLate);
  car.begin();
  for (int i = 1; i <= 30; ++i) {
    car.scan(0.1 * i, kSpeed * 0.1 * i);
    for (int k = 1; k <= 10; ++k) {
      car.imu(0.1 * i + 0.01 * k - kLate);
      ASSERT_GE(LisoFactorTestPeer{*car.liso}.imuSamples(), 1u);
    }
  }
  EXPECT_NEAR(car.turnSeen(3.0, 3.07), 0.07 * ImuDelivery::kYawRate, 1e-4);
}

TEST_F(LisoSubmap, AnImuBurstAfterAStallDoesNotEmptyTheBuffer)
{
  for (const double stall : {0.15, 0.25}) {
    ImuDelivery car;
    for (int i = -100; i <= 0; ++i) car.imu(0.01 * i);
    car.begin();
    std::vector<double> held;
    for (int i = 1; i <= 30; ++i) {
      for (int k = 9; k >= 0; --k) {
        const double t = 0.1 * i - 0.01 * k;
        if (t > 2.0 + 1e-6 && t < 2.0 + stall - 1e-6) {
          held.push_back(t);
          continue;
        }
        for (const double h : held) {
          car.imu(h);
          ASSERT_GE(LisoFactorTestPeer{*car.liso}.imuSamples(), 1u) << stall;
        }
        held.clear();
        car.imu(t);
      }
      car.scan(0.1 * i, kSpeed * 0.1 * i);
    }
    for (int k = 1; k <= 50; ++k) car.imu(3.0 + 0.01 * k);
    EXPECT_NEAR(car.turnSeen(3.0, 3.5), 0.5 * ImuDelivery::kYawRate, 1e-4) << stall;
  }
}

TEST_F(LisoSubmap, TrackingAgainOnARestartedRecordingUsesTheGyro)
{
  // The recording starts over 100 s or, too short to be taken for a restart of the clock, 0.5 s earlier
  for (const double back : {100.0, 0.5}) {
    ImuDelivery car;
    for (int i = -100; i <= 0; ++i) car.imu(0.01 * i);
    car.begin();
    for (int i = 1; i <= 10; ++i) {
      for (int k = 9; k >= 0; --k) car.imu(0.1 * i - 0.01 * k);
      car.scan(0.1 * i, kSpeed * 0.1 * i);
    }
    const double start = 1.0 - back;
    car.begin();
    // Until the first scan the samples since the start are kept: the last match belongs to the old recording
    for (int k = 1; k <= 20; ++k) car.imu(start + 0.01 * k);
    EXPECT_EQ(LisoFactorTestPeer{*car.liso}.imuSamples(), 20u) << back;
    car.scan(start + 0.2, 0.0);
    for (int k = 21; k <= 45; ++k) car.imu(start + 0.01 * k);
    EXPECT_NEAR(car.turnSeen(start + 0.2, start + 0.45), 0.25 * ImuDelivery::kYawRate, 1e-4) << back;
  }
}

TEST_F(LisoSubmap, ImuSamplesAreTakenAgainAfterAJumpBackOfTheClock)
{
  ImuDelivery car;
  for (int i = 0; i <= 100; ++i) car.imu(0.01 * i);
  car.imu(0.95);  // out of order: not used
  EXPECT_EQ(LisoFactorTestPeer{*car.liso}.imuSamples(), 101u);
  for (int i = 0; i <= 50; ++i) car.imu(-50.0 + 0.01 * i);
  EXPECT_EQ(LisoFactorTestPeer{*car.liso}.imuSamples(), 51u);
  EXPECT_NEAR(car.turnSeen(-50.0, -49.5), 0.5 * ImuDelivery::kYawRate, 1e-4);
}

}  // namespace
}  // namespace eidos
