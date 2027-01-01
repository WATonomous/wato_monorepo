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

// ImuFactor: the noise its factors carry.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <tf2_ros/buffer.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/imu_factor.hpp"

namespace
{

constexpr double kStart = 1000.0;
constexpr double kRate = 200.0;

class ImuFactorNoise : public ::testing::Test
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

  /// Samples of a vehicle at rest from kStart on, for `seconds`.
  void samples(double seconds)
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

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  eidos::MapManager map_;
  eidos::LockFreePose pose_;
  std::atomic<eidos::SlamState> state_{eidos::SlamState::TRACKING};
  std::unique_ptr<eidos::ImuFactor> plugin_;
  eidos::StampedFactorResult result_;
};

/// The bias is a state of the graph: its uncertainty must not be added to the configured noise again.
TEST_F(ImuFactorNoise, TheFactorCarriesTheConfiguredNoise)
{
  constexpr double kSeconds = 1.0;
  constexpr double kGyrCov = 4e-8;  // (rad/s)^2/Hz
  constexpr double kAccCov = 9e-4;  // (m/s^2)^2/Hz
  start({{"imu.gyr_cov", std::vector<double>(3, kGyrCov)}, {"imu.acc_cov", std::vector<double>(3, kAccCov)}});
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

}  // namespace
