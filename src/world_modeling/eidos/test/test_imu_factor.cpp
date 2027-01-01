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

// Options of ImuFactor: the position noise floor, the buffer, and values it must refuse. The velocity a chain starts with.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <tf2_ros/buffer.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/imu_factor.hpp"

namespace eidos
{

/// Samples without a subscription.
struct ImuFactorTestPeer
{
  ImuFactor & factor;

  void imu(const sensor_msgs::msg::Imu::SharedPtr & msg)
  {
    factor.imuCallback(msg);
  }

  std::size_t samples() const
  {
    return factor.buffer_.size();
  }

  double bufferMegabytes() const
  {
    return static_cast<double>(factor.buffer_.size() * sizeof(ImuFactor::Sample)) / 1e6;
  }
};

}  // namespace eidos

namespace
{

constexpr double kStart = 1000.0;
constexpr double kRate = 200.0;

class ImuOptions : public ::testing::Test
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

  void start(std::vector<rclcpp::Parameter> params)
  {
    params.emplace_back("imu.imu_topic", "/imu");
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "imu_factor_test", rclcpp::NodeOptions().parameter_overrides(params));
    node_->declare_parameter("frames.base_link", "base_link");
    node_->declare_parameter("frames.odometry", "odom");
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped mount;
    mount.header.frame_id = "base_link";
    mount.child_frame_id = "imu_link";
    mount.transform.rotation.w = 1.0;
    tf_->setTransform(mount, "test", true);
    plugin_ = std::make_unique<eidos::ImuFactor>();
    plugin_->initialize("imu", node_, tf_.get(), nullptr, &map_, &pose_, &state_);
    plugin_->activate();
  }

  /// Samples of a vehicle at rest from kStart on, for `seconds`, except in (hole_from, hole_to).
  void samples(double seconds, double hole_from = 0.0, double hole_to = 0.0)
  {
    auto pub = node_->create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS());
    pub->on_activate();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_->get_node_base_interface());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GT(pub->get_subscription_count(), 0u);
    for (int i = 0; i <= seconds * kRate; ++i) {
      if (i / kRate > hole_from && i / kRate < hole_to) continue;
      sensor_msgs::msg::Imu msg;
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + i / kRate) * 1e9)));
      msg.linear_acceleration.z = 9.80511;
      msg.orientation.w = 1.0;
      pub->publish(msg);
      executor.spin_some();
    }
    for (int i = 0; i < 20; ++i) executor.spin_once(std::chrono::milliseconds(5));
    ASSERT_TRUE(plugin_->isReady());
    plugin_->onTrackingBegin(gtsam::Pose3());
  }

  /// The IMU factor between two states, or nothing.
  const gtsam::CombinedImuFactor * between(double from, double to)
  {
    plugin_->latchFactor(gtsam::Symbol('x', 0), kStart + from);
    result_ = plugin_->latchFactor(gtsam::Symbol('x', 1), kStart + to);
    for (const auto & factor : result_.factors) {
      if (const auto * imu = dynamic_cast<const gtsam::CombinedImuFactor *>(factor.get())) return imu;
    }
    return nullptr;
  }

  /// Smallest position sigma of the factor over `dt` seconds (m).
  double positionSigma(double min_position_sigma, double dt)
  {
    start({{"imu.min_position_sigma", min_position_sigma}});
    samples(4.0);
    const auto * factor = between(2.0, 2.0 + dt);
    if (!factor) return -1.0;
    return std::sqrt(factor->preintegratedMeasurements().preintMeasCov().diagonal().segment<3>(3).minCoeff());
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  eidos::MapManager map_;
  eidos::LockFreePose pose_;
  std::atomic<eidos::SlamState> state_{eidos::SlamState::TRACKING};
  std::unique_ptr<eidos::ImuFactor> plugin_;
  eidos::StampedFactorResult result_;
};

TEST_F(ImuOptions, MinPositionSigmaIsAFloorForStatesCloseTogether)
{
  const double off = positionSigma(0.0, 0.001);
  ASSERT_GT(off, 0.0);
  EXPECT_LT(off, 1e-5);  // micrometres
  EXPECT_NEAR(positionSigma(0.001, 0.001), 0.001, 1e-5);
  // and hardly changes a factor of ordinary length
  EXPECT_NEAR(positionSigma(0.001, 1.0), positionSigma(0.0, 1.0), 3e-4);
}

/// The bias is a state of the graph: its uncertainty must not be added to the configured noise again.
TEST_F(ImuOptions, TheFactorCarriesTheConfiguredNoise)
{
  constexpr double kSeconds = 1.0;
  constexpr double kGyrCov = 4e-8;  // (rad/s)^2/Hz
  constexpr double kAccCov = 9e-4;  // (m/s^2)^2/Hz
  start(
    {{"imu.gyr_cov", std::vector<double>(3, kGyrCov)},
     {"imu.acc_cov", std::vector<double>(3, kAccCov)},
     {"imu.min_position_sigma", 0.0}});
  samples(4.0);
  const auto * factor = between(2.0, 2.0 + kSeconds);
  ASSERT_TRUE(factor);
  const gtsam::Vector sigmas = factor->preintegratedMeasurements().preintMeasCov().diagonal().cwiseSqrt();
  const double rotation = std::sqrt(kGyrCov * kSeconds);
  const double velocity = std::sqrt(kAccCov * kSeconds);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(sigmas(i), rotation, 0.2 * rotation) << "rotation, axis " << i;
    EXPECT_NEAR(sigmas(6 + i), velocity, 0.2 * velocity) << "velocity, axis " << i;
  }
}

TEST_F(ImuOptions, NegativeMinPositionSigmaIsRefused)
{
  EXPECT_THROW(start({{"imu.min_position_sigma", -0.001}}), std::invalid_argument);
  EXPECT_THROW(start({{"imu.min_position_sigma", std::nan("")}}), std::invalid_argument);
}

TEST_F(ImuOptions, MaxBufferLimitsTheTimeBetweenTwoStates)
{
  start({});
  samples(6.0);
  EXPECT_TRUE(between(1.5, 5.5));
  start({{"imu.max_buffer", 400}});  // the last 2 s
  samples(6.0);
  EXPECT_FALSE(between(1.5, 5.5));
  start({{"imu.max_buffer", 400}});
  samples(6.0);
  EXPECT_TRUE(between(4.5, 5.5));
  EXPECT_THROW(start({{"imu.max_buffer", 1}}), std::invalid_argument);
}

TEST_F(ImuOptions, TheDefaultBufferBridges300SecondsAt400Hz)
{
  // As long as LISO's own buffer: without LISO's link across a long gap this factor is all that holds the new state
  constexpr double kFast = 400.0;
  for (const double gap : {299.0, 302.0}) {
    start({});
    eidos::ImuFactorTestPeer peer{*plugin_};
    auto msg = std::make_shared<sensor_msgs::msg::Imu>();
    msg->linear_acceleration.z = 9.80511;
    msg->orientation.w = 1.0;
    for (int i = 0; i <= (2.0 + gap) * kFast; ++i) {
      msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + i / kFast) * 1e9)));
      peer.imu(msg);
      if (i == 2 * static_cast<int>(kFast)) {
        ASSERT_TRUE(plugin_->isReady());
        plugin_->onTrackingBegin(gtsam::Pose3());
        plugin_->latchFactor(gtsam::Symbol('x', 0), kStart + 2.0);
      }
    }
    const double megabytes = peer.bufferMegabytes();
    const auto before = std::chrono::steady_clock::now();
    result_ = plugin_->latchFactor(gtsam::Symbol('x', 1), kStart + 2.0 + gap);
    const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - before;
    bool bridged = false;
    for (const auto & f : result_.factors) {
      bridged |= dynamic_cast<const gtsam::CombinedImuFactor *>(f.get()) != nullptr;
    }
    std::cout << gap << " s: " << megabytes << " MB of samples, factor in " << took.count() << " ms\n";
    EXPECT_EQ(bridged, gap < 300.0);
  }
}

TEST_F(ImuOptions, SamplesThatArriveDuringALongFactorAreNotLost)
{
  // Building the factor over a long outage takes up to 0.26 s, and samples wait for it in the subscription
  start({});
  auto pub = node_->create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::SensorDataQoS().keep_last(200));
  pub->on_activate();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  constexpr std::size_t kSamples = 120;  // 0.3 s at 400 Hz
  for (std::size_t i = 0; i < kSamples; ++i) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround((kStart + i / 400.0) * 1e9)));
    pub->publish(msg);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  for (std::size_t i = 0; i < 2 * kSamples; ++i) executor.spin_once(std::chrono::milliseconds(2));
  EXPECT_EQ(eidos::ImuFactorTestPeer{*plugin_}.samples(), kSamples);
}

/// The velocity prior's mean and sigma in the result of a latch.
struct VelocityPrior
{
  gtsam::Vector3 mean;
  double sigma;
};

std::optional<VelocityPrior> velocityPrior(const eidos::StampedFactorResult & result)
{
  for (const auto & f : result.factors) {
    const auto * prior = dynamic_cast<const gtsam::PriorFactor<gtsam::Vector3> *>(f.get());
    if (prior) {
      const auto & noise = dynamic_cast<const gtsam::noiseModel::Diagonal &>(*prior->noiseModel());
      return VelocityPrior{prior->prior(), noise.sigmas()(0)};
    }
  }
  return std::nullopt;
}

/// A car that drives straight on at 10 m/s, whose IMU reads the same as at rest.
class StraightDrive : public ImuOptions
{
protected:
  static constexpr double kSpeed = 10.0;

  /// States at `times`, joined by LiDAR-like links and by what the plugin returns, optimized after each one.
  void drive(const std::vector<double> & times)
  {
    gtsam::NonlinearFactorGraph graph;
    const auto link = gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector6() << gtsam::Vector3::Constant(1e-3), gtsam::Vector3::Constant(0.1)).finished());
    for (std::size_t i = 0; i < times.size(); ++i) {
      const gtsam::Key key = gtsam::Symbol('x', i);
      result_ = plugin_->latchFactor(key, kStart + times[i]);
      graph.push_back(result_.factors.begin(), result_.factors.end());
      values_.insert(result_.values);
      const gtsam::Pose3 truth(gtsam::Rot3(), gtsam::Point3(kSpeed * (times[i] - times[0]), 0.0, 0.0));
      if (!values_.exists(key)) values_.insert(key, truth);
      if (i == 0) {
        graph.addPrior(key, truth, link);
      } else {
        const gtsam::Pose3 moved(gtsam::Rot3(), gtsam::Point3(kSpeed * (times[i] - times[i - 1]), 0.0, 0.0));
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(gtsam::Symbol('x', i - 1), key, moved, link);
      }
      if (const auto prior = velocityPrior(result_)) priors_.push_back(*prior);
      values_ = gtsam::LevenbergMarquardtOptimizer(graph, values_).optimize();
      plugin_->onOptimizationComplete(values_, false);
    }
    for (std::size_t i = 0; i < times.size(); ++i) {
      EXPECT_NEAR(values_.at<gtsam::Pose3>(gtsam::Symbol('x', i)).x(), kSpeed * (times[i] - times[0]), 0.1)
        << "state " << i;
    }
    EXPECT_NEAR(
      values_.at<gtsam::Vector3>(eidos::ImuFactor::velocityKey(gtsam::Symbol('x', times.size() - 1))).x(), kSpeed, 0.5);
  }

  gtsam::Values values_;
  std::vector<VelocityPrior> priors_;
};

TEST_F(StraightDrive, TheFirstStateDoesNotClaimToStand)
{
  start({});
  samples(6.0);
  drive({2.0, 3.0, 4.0, 5.0});
  ASSERT_EQ(priors_.size(), 1u);
  EXPECT_GE(priors_[0].sigma, kSpeed);
}

TEST_F(StraightDrive, WithoutTheStartSettingTheFirstStateHasTheLoosePrior)
{
  start({});
  samples(6.0);
  drive({2.0, 3.0, 4.0, 5.0});
  ASSERT_EQ(priors_.size(), 1u);
  EXPECT_EQ(priors_[0].mean.norm(), 0.0);
  EXPECT_DOUBLE_EQ(priors_[0].sigma, 10.0);
}

TEST_F(StraightDrive, WithoutTheStartSettingTheFirstStateFollowsTheMovingOne)
{
  start({rclcpp::Parameter("imu.prior.velocity_sigma_moving", 30.0)});
  samples(3.0);
  const auto prior = velocityPrior(plugin_->latchFactor(gtsam::Symbol('x', 0), kStart + 2.0));
  ASSERT_TRUE(prior);
  EXPECT_DOUBLE_EQ(prior->sigma, 30.0);
}

TEST_F(StraightDrive, TheStartSettingReachesOnlyTheFirstState)
{
  start({rclcpp::Parameter("imu.prior.velocity_sigma_start", 0.05)});
  samples(28.0, 4.2, 24.0);
  const auto sigma = [this](int i, double t) {
    const auto prior = velocityPrior(plugin_->latchFactor(gtsam::Symbol('x', i), kStart + t));
    return prior ? prior->sigma : 0.0;
  };
  EXPECT_DOUBLE_EQ(sigma(0, 2.0), 0.05);
  EXPECT_DOUBLE_EQ(sigma(1, 3.0), 0.0);  // an IMU factor, no prior
  EXPECT_DOUBLE_EQ(sigma(2, 25.0), 10.0);  // a new chain after the hole
  plugin_->onTrackingBegin(gtsam::Pose3());
  EXPECT_DOUBLE_EQ(sigma(3, 26.0), 10.0);  // tracking begins again
}

TEST_F(StraightDrive, AShortHoleKeepsTheVelocity)
{
  start({});
  samples(9.0, 4.2, 5.8);
  drive({2.0, 3.0, 4.0, 6.0, 7.0, 8.0});
  ASSERT_EQ(priors_.size(), 2u);
  EXPECT_NEAR(priors_[1].mean.x(), kSpeed, 0.5);
  EXPECT_NEAR(priors_[1].sigma, 6.0, 1e-6);  // 3 m/s^2 over the 2 s since the state before
}

TEST_F(StraightDrive, ALongHoleForgetsTheVelocity)
{
  start({});
  samples(28.0, 4.2, 24.0);
  drive({2.0, 3.0, 4.0, 25.0, 26.0, 27.0});
  ASSERT_EQ(priors_.size(), 2u);
  EXPECT_EQ(priors_[1].mean.norm(), 0.0);
  EXPECT_GE(priors_[1].sigma, kSpeed);
}

TEST_F(StraightDrive, AVelocityThatIsOnlyAPriorIsNotCarriedOver)
{
  start({});
  samples(7.0, 2.2, 3.8);
  drive({2.0, 4.0, 5.0, 6.0});  // the hole follows the first state at once
  ASSERT_EQ(priors_.size(), 2u);
  EXPECT_GE(priors_[1].sigma, kSpeed);
}

}  // namespace
