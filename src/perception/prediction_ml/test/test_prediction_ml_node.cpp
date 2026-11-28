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

#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "prediction_ml/prediction_ml_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

namespace
{

template <typename MessageT>
std::shared_ptr<MessageT> stamped(const std::int32_t seconds)
{
  auto message = std::make_shared<MessageT>();
  message->header.stamp.sec = seconds;
  return message;
}

// Odometry in odom at (x, 0) with heading yaw, driving forward at speed.
nav_msgs::msg::Odometry::SharedPtr odometry(
  const double stamp_s,
  const double x,
  const double yaw,
  const double speed,
  const std::string & child = "base_footprint")
{
  auto message = std::make_shared<nav_msgs::msg::Odometry>();
  message->header.stamp = rclcpp::Time(static_cast<int64_t>(stamp_s * 1.0e9));
  message->header.frame_id = "odom";
  message->child_frame_id = child;
  message->pose.pose.position.x = x;
  message->pose.pose.orientation.z = std::sin(yaw / 2.0);
  message->pose.pose.orientation.w = std::cos(yaw / 2.0);
  message->twist.twist.linear.x = speed;
  return message;
}

}  // namespace

TEST(ExactStampJoiner, CompletesOutOfOrderOnceWithoutBorrowingStaleInputs)
{
  prediction_ml::ExactStampJoiner joiner;

  EXPECT_FALSE(joiner.addTracks(stamped<vision_msgs::msg::Detection3DArray>(10)));
  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(9)));
  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(10)));
  auto complete = joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(10));

  ASSERT_TRUE(complete);
  EXPECT_EQ(complete->tracks->header.stamp.sec, 10);
  EXPECT_EQ(complete->odometry->header.stamp.sec, 10);
  EXPECT_EQ(complete->lanelet->header.stamp.sec, 10);

  EXPECT_FALSE(joiner.addTracks(stamped<vision_msgs::msg::Detection3DArray>(10)));
  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(10)));
  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(10)));
}

TEST(ExactStampJoiner, MissingInputAndZeroStampNeverComplete)
{
  prediction_ml::ExactStampJoiner joiner;

  EXPECT_FALSE(joiner.addTracks(stamped<vision_msgs::msg::Detection3DArray>(20)));
  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(20)));
  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(0)));
  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(21)));
}

TEST(ExactStampJoiner, EvictsOldestPendingMessageAtCapacity)
{
  prediction_ml::ExactStampJoiner joiner;
  for (std::int32_t stamp = 1; stamp <= 33; ++stamp) {
    EXPECT_FALSE(joiner.addTracks(stamped<vision_msgs::msg::Detection3DArray>(stamp)));
  }

  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(1)));
  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(1)));

  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(2)));
  EXPECT_TRUE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(2)));
}

TEST(ExactStampJoiner, ClearDropsEveryPartialTuple)
{
  prediction_ml::ExactStampJoiner joiner;
  EXPECT_FALSE(joiner.addTracks(stamped<vision_msgs::msg::Detection3DArray>(30)));
  EXPECT_FALSE(joiner.addOdometry(stamped<nav_msgs::msg::Odometry>(30)));

  joiner.clear();

  EXPECT_FALSE(joiner.addLanelet(stamped<lanelet_msgs::msg::LaneletAhead>(30)));
}

TEST(TransformTracks, ReexpressesPoseOrientationAndVelocityInTargetFrame)
{
  // lidar_cc sits at map (10, 0), yawed +90 deg.
  const double half = std::sqrt(0.5);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "lidar_cc";
  transform.transform.translation.x = 10.0;
  transform.transform.rotation.z = half;
  transform.transform.rotation.w = half;

  vision_msgs::msg::Detection3D detection;
  detection.id = "7";
  detection.bbox.center.position.x = 1.0;  // 1 m ahead of the sensor -> map (10, 1)
  detection.bbox.center.orientation.w = 1.0;
  vision_msgs::msg::ObjectHypothesisWithPose velocity;
  velocity.hypothesis.class_id = "linear_velocity";
  velocity.hypothesis.score = 1.0;
  velocity.pose.pose.position.x = 2.0;  // forward in lidar_cc -> +y in map
  detection.results.push_back(velocity);
  vision_msgs::msg::Detection3DArray tracks;
  tracks.header.frame_id = "lidar_cc";
  tracks.header.stamp.sec = 5;
  tracks.detections.push_back(detection);

  const auto out = prediction_ml::transformTracks(tracks, transform);

  EXPECT_EQ(out.header.frame_id, "map");
  EXPECT_EQ(out.header.stamp.sec, 5);
  ASSERT_EQ(out.detections.size(), 1U);
  EXPECT_EQ(out.detections[0].header.frame_id, "map");
  const auto & center = out.detections[0].bbox.center;
  EXPECT_NEAR(center.position.x, 10.0, 1e-9);
  EXPECT_NEAR(center.position.y, 1.0, 1e-9);
  EXPECT_NEAR(center.orientation.z, half, 1e-9);
  EXPECT_NEAR(center.orientation.w, half, 1e-9);
  const auto & v = out.detections[0].results[0].pose.pose.position;
  EXPECT_NEAR(v.x, 0.0, 1e-9);
  EXPECT_NEAR(v.y, 2.0, 1e-9);
  EXPECT_NEAR(v.z, 0.0, 1e-9);
}

TEST(OdometryAt, InterpolatesPoseAndTwistBetweenSamples)
{
  const double half_pi = std::acos(0.0);
  const std::deque<nav_msgs::msg::Odometry::SharedPtr> buffer{
    odometry(100.0, 10.0, 0.0, 4.0), odometry(100.1, 11.0, half_pi, 6.0)};

  const auto ego = prediction_ml::odometryAt(buffer, 100.025, 0.2);

  ASSERT_TRUE(ego);
  EXPECT_NEAR(rclcpp::Time(ego->header.stamp).seconds(), 100.025, 1e-6);
  EXPECT_EQ(ego->header.frame_id, "odom");
  EXPECT_EQ(ego->child_frame_id, "base_footprint");
  EXPECT_NEAR(ego->pose.pose.position.x, 10.25, 1e-6);
  EXPECT_NEAR(2.0 * std::atan2(ego->pose.pose.orientation.z, ego->pose.pose.orientation.w), half_pi / 4.0, 1e-6);
  EXPECT_NEAR(ego->twist.twist.linear.x, 4.5, 1e-6);
}

TEST(OdometryAt, MissingOrStaleOdometryGivesNothing)
{
  std::deque<nav_msgs::msg::Odometry::SharedPtr> buffer;
  EXPECT_FALSE(prediction_ml::odometryAt(buffer, 100.0, 0.2));

  buffer = {odometry(100.0, 10.0, 0.0, 4.0), odometry(101.0, 14.0, 0.0, 4.0)};
  EXPECT_NEAR(prediction_ml::odometryAt(buffer, 101.15, 0.2)->pose.pose.position.x, 14.0, 1e-9);  // nearest
  EXPECT_NEAR(prediction_ml::odometryAt(buffer, 99.9, 0.2)->pose.pose.position.x, 10.0, 1e-9);
  EXPECT_FALSE(prediction_ml::odometryAt(buffer, 101.3, 0.2));  // odometry stalled
  EXPECT_FALSE(prediction_ml::odometryAt(buffer, 99.7, 0.2));  // odometry lags the tracks
  EXPECT_FALSE(prediction_ml::odometryAt(buffer, 100.5, 0.2));  // a dropout between samples
}

TEST(LanesForFrame, FreshLanesMoveIntoTheOdometryFrame)
{
  // eidos map -> odom: odom is map shifted by (+5, 0) and turned +90 deg.
  const double half = std::sqrt(0.5);
  geometry_msgs::msg::TransformStamped odom_from_map;
  odom_from_map.header.frame_id = "odom";
  odom_from_map.child_frame_id = "map";
  odom_from_map.transform.translation.x = 5.0;
  odom_from_map.transform.rotation.z = half;
  odom_from_map.transform.rotation.w = half;
  auto lanes = stamped<lanelet_msgs::msg::LaneletAhead>(100);
  lanes->header.frame_id = "map";
  lanes->lanelets.resize(1);
  geometry_msgs::msg::Point point;
  point.x = 1.0;
  lanes->lanelets[0].centerline = {point};

  const auto out = prediction_ml::lanesForFrame(lanes, 100.3, 0.5, odom_from_map);

  ASSERT_TRUE(out);
  EXPECT_EQ(out->header.frame_id, "odom");
  EXPECT_NEAR(out->lanelets[0].centerline[0].x, 5.0, 1e-9);
  EXPECT_NEAR(out->lanelets[0].centerline[0].y, 1.0, 1e-9);
}

TEST(LanesForFrame, AbsentStaleOrUntransformableLanesGiveNoMap)
{
  geometry_msgs::msg::TransformStamped identity;
  identity.header.frame_id = "odom";
  identity.transform.rotation.w = 1.0;
  auto lanes = stamped<lanelet_msgs::msg::LaneletAhead>(100);

  EXPECT_TRUE(prediction_ml::lanesForFrame(lanes, 100.4, 0.5, identity));
  EXPECT_FALSE(prediction_ml::lanesForFrame(nullptr, 100.0, 0.5, identity));  // world_modeling down
  EXPECT_FALSE(prediction_ml::lanesForFrame(lanes, 100.6, 0.5, identity));  // stale
  EXPECT_FALSE(prediction_ml::lanesForFrame(lanes, 100.0, 0.5, std::nullopt));  // TF lookup failed
}

TEST(PredictionMlNode, ConfiguresSeparateProductionAndMtrDiagnosticPublishers)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/world_modeling"});
  options.parameter_overrides({rclcpp::Parameter("mtr.pinned_target_ids", std::vector<std::string>{"__ego__"})});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const auto production = node->get_publishers_info_by_topic("/world_modeling/world_object_seeds");
  const auto diagnostics = node->get_publishers_info_by_topic("/world_modeling/mtr_predictions");
  EXPECT_EQ(production.size(), 1U);
  EXPECT_EQ(diagnostics.size(), 1U);
  ASSERT_EQ(diagnostics.front().topic_type(), "world_model_msgs/msg/WorldObjectArray");

  EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, UnknownMtrModeConfiguresFallbackOnly)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  // A misspelled mode logs an ERROR but must not stop the only seeds publisher from configuring.
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/world_modeling"});
  options.parameter_overrides({rclcpp::Parameter("mtr.mode", "tensortr")});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, ParamsFileAppliesUnderBringupNamespace)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/perception", "--params-file", PREDICTION_ML_PARAMS_FILE});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);

  const auto & overrides = node->get_node_parameters_interface()->get_parameter_overrides();
  EXPECT_EQ(overrides.count("mtr.mode"), 1U) << "params.yaml does not match /perception/prediction_ml_node";

  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, PublishesFallbackInTrackFrameWhenTransformIsMissing)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/world_modeling"});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto io = std::make_shared<rclcpp::Node>("tf_missing_io");
  auto tracks_pub = io->create_publisher<vision_msgs::msg::Detection3DArray>("/world_modeling/tracks_3d", 10);
  world_model_msgs::msg::WorldObjectArray::SharedPtr seeds;
  auto seeds_sub = io->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/world_modeling/world_object_seeds", 10, [&seeds](world_model_msgs::msg::WorldObjectArray::SharedPtr msg) {
      seeds = msg;
    });

  // No odometry, so nothing can move lidar_cc tracks into map.
  vision_msgs::msg::Detection3DArray tracks;
  tracks.header.frame_id = "lidar_cc";
  tracks.header.stamp.sec = 100;
  vision_msgs::msg::Detection3D detection;
  detection.id = "7";
  detection.bbox.center.orientation.w = 1.0;
  detection.bbox.size.x = 4.5;
  tracks.detections.push_back(detection);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  // Publish every 200 ms, not every spin, so the seeds subscription is not starved.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  auto next_publish = std::chrono::steady_clock::now();
  while (!seeds && std::chrono::steady_clock::now() < deadline) {
    if (std::chrono::steady_clock::now() >= next_publish) {
      tracks_pub->publish(tracks);
      next_publish += std::chrono::milliseconds(200);
    }
    executor.spin_some(std::chrono::milliseconds(20));
  }

  ASSERT_TRUE(seeds) << "no world_object_seeds while the map transform is missing";
  EXPECT_EQ(seeds->header.frame_id, "lidar_cc");
  ASSERT_EQ(seeds->objects.size(), 1U);
  EXPECT_EQ(seeds->objects[0].detection.id, "7");
  ASSERT_EQ(seeds->objects[0].predictions.size(), 1U);
  EXPECT_EQ(seeds->objects[0].predictions[0].poses.size(), 15U);  // 3.0 s / 0.2 s
  EXPECT_EQ(seeds->objects[0].predictions[0].poses[0].header.frame_id, "lidar_cc");

  executor.remove_node(io);
  executor.remove_node(node->get_node_base_interface());
  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, NegativeTrackStampIsDroppedNotFatal)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/world_modeling"});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto io = std::make_shared<rclcpp::Node>("negative_stamp_io");
  auto tracks_pub = io->create_publisher<vision_msgs::msg::Detection3DArray>("/world_modeling/tracks_3d", 10);
  std::vector<world_model_msgs::msg::WorldObjectArray::SharedPtr> seeds;
  auto seeds_sub = io->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/world_modeling/world_object_seeds", 10, [&seeds](world_model_msgs::msg::WorldObjectArray::SharedPtr msg) {
      seeds.push_back(msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto spin_until = [&executor](const std::function<bool()> & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(20));
    }
    return done();
  };
  ASSERT_TRUE(
    spin_until([&] { return tracks_pub->get_subscription_count() > 0 && seeds_sub->get_publisher_count() > 0; }));

  vision_msgs::msg::Detection3DArray tracks;
  tracks.header.frame_id = "map";
  tracks.header.stamp.sec = -1;  // rclcpp::Time would throw on this
  tracks_pub->publish(tracks);
  tracks.header.stamp.sec = 100;
  tracks_pub->publish(tracks);

  ASSERT_TRUE(spin_until([&] { return !seeds.empty(); }));
  for (const auto & output : seeds) {
    EXPECT_EQ(output->header.stamp.sec, 100) << "the negative-stamp frame must be dropped";
  }

  executor.remove_node(io);
  executor.remove_node(node->get_node_base_interface());
  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, DefaultFallbackUsesMeasuredVelocityParkedStaysPut)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  // Defaults: MTR disabled.
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/world_modeling"});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto io = std::make_shared<rclcpp::Node>("fallback_io");
  auto tracks_pub = io->create_publisher<vision_msgs::msg::Detection3DArray>("/world_modeling/tracks_3d", 10);
  std::vector<world_model_msgs::msg::WorldObjectArray::SharedPtr> seeds;
  auto seeds_sub = io->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/world_modeling/world_object_seeds", 10, [&seeds](world_model_msgs::msg::WorldObjectArray::SharedPtr msg) {
      seeds.push_back(msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto spin_until = [&executor](const std::function<bool()> & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(20));
    }
    return done();
  };
  ASSERT_TRUE(
    spin_until([&] { return tracks_pub->get_subscription_count() > 0 && seeds_sub->get_publisher_count() > 0; }));

  const auto car = [](const std::string & id, double x, double y) {
    vision_msgs::msg::Detection3D detection;
    detection.id = id;
    detection.bbox.center.position.x = x;
    detection.bbox.center.position.y = y;
    detection.bbox.center.orientation.w = 1.0;
    detection.bbox.size.x = 4.5;  // above the 3.5 m threshold: the old prior drew 5 m/s for both
    detection.bbox.size.y = 2.0;
    detection.bbox.size.z = 1.6;
    vision_msgs::msg::ObjectHypothesisWithPose label;
    label.hypothesis.class_id = "car";
    label.hypothesis.score = 1.0;
    detection.results.push_back(label);
    vision_msgs::msg::ObjectHypothesisWithPose velocity;  // tracker velocity lags, as tracking's Kalman does
    velocity.hypothesis.class_id = "linear_velocity";
    velocity.hypothesis.score = 1.0;
    velocity.pose.pose.position.x = 0.3;
    detection.results.push_back(velocity);
    return detection;
  };
  for (int k = 0; k <= 5; ++k) {  // 0.5 s of history: parked at (20, 5), mover at 10 m/s along x
    vision_msgs::msg::Detection3DArray tracks;
    tracks.header.frame_id = "odom";  // already in the default map_frame: no odometry needed
    tracks.header.stamp.sec = 100;
    tracks.header.stamp.nanosec = static_cast<uint32_t>(k) * 100000000U;
    tracks.detections = {car("parked", 20.0, 5.0), car("mover", 10.0 + k, 0.0)};
    tracks_pub->publish(tracks);
    ASSERT_TRUE(spin_until([&] { return seeds.size() == static_cast<std::size_t>(k + 1); }));
  }

  const auto & last = *seeds.back();
  ASSERT_EQ(last.objects.size(), 2U);
  const auto & parked = last.objects[0].predictions.at(0).poses;
  const auto & mover = last.objects[1].predictions.at(0).poses;
  ASSERT_EQ(parked.size(), 15U);
  ASSERT_EQ(mover.size(), 15U);
  EXPECT_DOUBLE_EQ(parked.back().pose.position.x, 20.0) << "a parked car gets a zero-length path";
  EXPECT_DOUBLE_EQ(parked.back().pose.position.y, 5.0);
  EXPECT_NEAR(mover.front().pose.position.x, 15.0 + 10.0 * 0.2, 1e-6) << "measured 10 m/s, not the 5 m/s prior";
  EXPECT_NEAR(mover.back().pose.position.x, 15.0 + 10.0 * 3.0, 1e-6);

  executor.remove_node(io);
  executor.remove_node(node->get_node_base_interface());
  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, OdometryMovesTracksIntoOdomAndSeedsBackOut)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/perception"});
  options.parameter_overrides({rclcpp::Parameter("map_frame", "odom")});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto io = std::make_shared<rclcpp::Node>("odom_io");
  // lidar_cc 1 m ahead of base_footprint, as a static mount.
  tf2_ros::StaticTransformBroadcaster mount(io);
  geometry_msgs::msg::TransformStamped lidar;
  lidar.header.frame_id = "base_footprint";
  lidar.child_frame_id = "lidar_cc";
  lidar.transform.translation.x = 1.0;
  lidar.transform.rotation.w = 1.0;
  mount.sendTransform(lidar);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>("/interfacing/can_state_estimator/odom", 50);
  auto tracks_pub = io->create_publisher<vision_msgs::msg::Detection3DArray>("/perception/tracks_3d", 10);
  std::vector<world_model_msgs::msg::WorldObjectArray::SharedPtr> seeds;
  auto seeds_sub = io->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/perception/world_object_seeds", 10, [&seeds](world_model_msgs::msg::WorldObjectArray::SharedPtr msg) {
      seeds.push_back(msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto spin_until = [&executor](const std::function<bool()> & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(20));
    }
    return done();
  };
  ASSERT_TRUE(spin_until([&] {
    return odom_pub->get_subscription_count() > 0 && tracks_pub->get_subscription_count() > 0 &&
           seeds_sub->get_publisher_count() > 0;
  }));
  const auto spin_for = [&spin_until](const std::chrono::milliseconds duration) {
    const auto until = std::chrono::steady_clock::now() + duration;
    spin_until([until] { return std::chrono::steady_clock::now() > until; });
  };
  spin_for(std::chrono::milliseconds(300));  // the static TF reaches the node

  // Ego drives +x at 10 m/s (x = 10 at t = 100). "mover" keeps pace 2 m ahead of the lidar; "parked"
  // stands at odom x = 50. Odometry samples bracket each track stamp, as on the car.
  const auto ego_x = [](const double t) { return 10.0 + 10.0 * (t - 100.0); };
  const auto car = [](const std::string & id, const double x) {
    vision_msgs::msg::Detection3D detection;
    detection.id = id;
    detection.bbox.center.position.x = x;
    detection.bbox.center.orientation.w = 1.0;
    detection.bbox.size.x = 4.5;
    detection.bbox.size.y = 2.0;
    detection.bbox.size.z = 1.6;
    vision_msgs::msg::ObjectHypothesisWithPose label;  // only agents enter the history
    label.hypothesis.class_id = "car";
    label.hypothesis.score = 1.0;
    detection.results.push_back(label);
    return detection;
  };
  const auto frame = [&](const int k, const std::string & child) {
    const double t = 100.0 + 0.1 * k;
    odom_pub->publish(*odometry(t - 0.05, ego_x(t - 0.05), 0.0, 10.0, child));
    odom_pub->publish(*odometry(t + 0.05, ego_x(t + 0.05), 0.0, 10.0, child));
    spin_for(std::chrono::milliseconds(50));  // odometry before the tracks
    vision_msgs::msg::Detection3DArray tracks;
    tracks.header.frame_id = "lidar_cc";
    tracks.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1.0e9)));
    tracks.detections = {car("mover", 2.0), car("parked", 50.0 - ego_x(t) - 1.0)};
    const auto before = seeds.size();
    tracks_pub->publish(tracks);
    return spin_until([&] { return seeds.size() > before; });
  };
  for (int k = 0; k <= 7; ++k) {  // 0.7 s: the fallback measures speed over at least 0.5 s
    ASSERT_TRUE(frame(k, "base_footprint"));
  }
  {
    const auto & last = *seeds.back();
    EXPECT_EQ(last.header.frame_id, "lidar_cc") << "seeds go back to the tracks' frame";
    ASSERT_EQ(last.objects.size(), 2U);
    const auto & mover = last.objects[0];
    const auto & parked = last.objects[1];
    EXPECT_NEAR(mover.detection.bbox.center.position.x, 2.0, 1e-6);
    EXPECT_EQ(mover.predictions.at(0).poses.back().header.frame_id, "lidar_cc");
    EXPECT_NEAR(mover.predictions.at(0).poses.back().pose.position.x, 2.0 + 10.0 * 3.0, 1e-3)
      << "measured 10 m/s in odom";
    EXPECT_NEAR(parked.predictions.at(0).poses.back().pose.position.x, parked.detection.bbox.center.position.x, 1e-6)
      << "a parked car stays put although it moves through lidar_cc";
  }

  // Odometry with the wrong child frame empties the buffer: fallback only (no tracker velocity, so a
  // zero-length path), still in the tracks' frame.
  ASSERT_TRUE(frame(8, "base_link"));
  const auto & mover = seeds.back()->objects.at(0);
  EXPECT_EQ(seeds.back()->header.frame_id, "lidar_cc");
  EXPECT_NEAR(mover.predictions.at(0).poses.back().pose.position.x, 2.0, 1e-9);

  executor.remove_node(io);
  executor.remove_node(node->get_node_base_interface());
  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMlNode, OdometryFallsBackThenAssumesStoppedAndRestartsHistoryOnSwitch)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=/perception"});
  options.parameter_overrides(
    {rclcpp::Parameter("map_frame", "odom"),
     rclcpp::Parameter("odometry_topic", "/gps_odom"),
     rclcpp::Parameter("mtr.ego_velocity_child_frame", "base_link"),
     rclcpp::Parameter("odometry_fallback_topic", "/can_odom"),
     rclcpp::Parameter("odometry_fallback_child_frame", "base_footprint"),
     rclcpp::Parameter("odometry_reject_zero_covariance", true),
     rclcpp::Parameter("odometry_assume_stopped", true)});
  auto node = std::make_shared<prediction_ml::PredictionMlNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto io = std::make_shared<rclcpp::Node>("fallback_io");
  // lidar_cc 1 m ahead of base_footprint; base_link coincides with base_footprint (a frame has one parent).
  tf2_ros::StaticTransformBroadcaster mount(io);
  std::vector<geometry_msgs::msg::TransformStamped> mounts(2);
  mounts[0].header.frame_id = "base_footprint";
  mounts[0].child_frame_id = "lidar_cc";
  mounts[0].transform.translation.x = 1.0;
  mounts[1].header.frame_id = "base_footprint";
  mounts[1].child_frame_id = "base_link";
  for (auto & m : mounts) {
    m.transform.rotation.w = 1.0;
  }
  mount.sendTransform(mounts);
  auto gps_pub = io->create_publisher<nav_msgs::msg::Odometry>("/gps_odom", 50);
  auto can_pub = io->create_publisher<nav_msgs::msg::Odometry>("/can_odom", 50);
  auto tracks_pub = io->create_publisher<vision_msgs::msg::Detection3DArray>("/perception/tracks_3d", 10);
  std::vector<world_model_msgs::msg::WorldObjectArray::SharedPtr> seeds;
  auto seeds_sub = io->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/perception/world_object_seeds", 10, [&seeds](world_model_msgs::msg::WorldObjectArray::SharedPtr msg) {
      seeds.push_back(msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto spin_until = [&executor](const std::function<bool()> & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(20));
    }
    return done();
  };
  ASSERT_TRUE(spin_until([&] {
    return gps_pub->get_subscription_count() > 0 && can_pub->get_subscription_count() > 0 &&
           tracks_pub->get_subscription_count() > 0 && seeds_sub->get_publisher_count() > 0;
  }));
  const auto spin_for = [&spin_until](const std::chrono::milliseconds duration) {
    const auto until = std::chrono::steady_clock::now() + duration;
    spin_until([until] { return std::chrono::steady_clock::now() > until; });
  };
  spin_for(std::chrono::milliseconds(300));  // the static TF reaches the node

  // Ego drives +x at 10 m/s; "mover" keeps pace 2 m ahead of the lidar. GPS odometry has its origin
  // 1000 m away from CAN's, so history mixed across a switch would measure a huge speed. Without a fix
  // the Novatel driver publishes a still identity pose with all-zero covariance.
  const auto ego_x = [](const double t) { return 10.0 + 10.0 * (t - 100.0); };
  const auto frame = [&](const int k, const bool gps_fix, const bool can) {
    const double t = 100.0 + 0.1 * k;
    for (const double s : {t - 0.05, t + 0.05}) {
      if (gps_fix) {
        auto fix = odometry(s, 1000.0 + ego_x(s), 0.0, 10.0, "base_link");
        fix->pose.covariance[0] = fix->pose.covariance[7] = 8.0;
        gps_pub->publish(*fix);
      } else {
        gps_pub->publish(*odometry(s, 0.0, 0.0, 0.0, "base_link"));
      }
      if (can) {
        can_pub->publish(*odometry(s, ego_x(s), 0.0, 10.0, "base_footprint"));
      }
    }
    spin_for(std::chrono::milliseconds(50));  // odometry before the tracks
    vision_msgs::msg::Detection3DArray tracks;
    tracks.header.frame_id = "lidar_cc";
    tracks.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1.0e9)));
    const auto car = [](const std::string & id, const double x) {
      vision_msgs::msg::Detection3D detection;
      detection.id = id;
      detection.bbox.center.position.x = x;
      detection.bbox.center.orientation.w = 1.0;
      detection.bbox.size.x = 4.5;
      detection.bbox.size.y = 2.0;
      detection.bbox.size.z = 1.6;
      vision_msgs::msg::ObjectHypothesisWithPose label;  // only agents enter the history
      label.hypothesis.class_id = "car";
      label.hypothesis.score = 1.0;
      detection.results.push_back(label);
      return detection;
    };
    tracks.detections = {car("mover", 2.0)};
    if (!gps_fix && !can) {  // parked, ignition off: another car drives past at 5 m/s
      tracks.detections.push_back(car("passer", 20.0 + 5.0 * (t - 100.0)));
    }
    const auto before = seeds.size();
    tracks_pub->publish(tracks);
    return spin_until([&] { return seeds.size() > before; });
  };
  const auto path_end = [&seeds](const std::size_t object = 0) {
    return seeds.back()->objects.at(object).predictions.at(0).poses.back().pose.position.x;
  };

  for (int k = 0; k <= 7; ++k) {  // no GPS fix and CAN off: assumed stopped at the origin
    ASSERT_TRUE(frame(k, false, false));
  }
  EXPECT_NEAR(path_end(), 2.0, 1e-9) << "ego and mover both stand still";
  EXPECT_NEAR(path_end(1), 23.5 + 5.0 * 3.0, 1e-3) << "measured 5 m/s against the stopped ego";

  for (int k = 8; k <= 15; ++k) {  // CAN on; GPS zero-covariance origin poses are ignored
    ASSERT_TRUE(frame(k, false, true));
  }
  EXPECT_NEAR(path_end(), 2.0 + 10.0 * 3.0, 1e-3) << "fallback odometry measured 10 m/s";

  ASSERT_TRUE(frame(16, true, true));  // GPS fix: preferred again, history restarted
  EXPECT_NEAR(path_end(), 2.0, 1e-9) << "one sample after the switch: no measured speed yet";

  for (int k = 17; k <= 24; ++k) {
    ASSERT_TRUE(frame(k, true, true));
  }
  EXPECT_EQ(seeds.back()->header.frame_id, "lidar_cc");
  EXPECT_NEAR(path_end(), 2.0 + 10.0 * 3.0, 1e-3) << "10 m/s again, not the 1000 m origin jump";

  executor.remove_node(io);
  executor.remove_node(node->get_node_base_interface());
  node.reset();
  rclcpp::shutdown();
}

TEST(PredictionMarkers, OneLinePerPathInSeedFrameBestPathHighlighted)
{
  using visualization_msgs::msg::Marker;
  const auto prediction = [](const double conf, const int poses) {
    world_model_msgs::msg::Prediction p;
    p.conf = conf;
    for (int i = 0; i < poses; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = i;
      p.poses.push_back(pose);
    }
    return p;
  };
  world_model_msgs::msg::WorldObjectArray seeds;
  seeds.header.frame_id = "lidar_cc";
  seeds.header.stamp.sec = 42;
  world_model_msgs::msg::WorldObject object;
  object.predictions = {prediction(0.2, 15), prediction(0.6, 15), prediction(0.9, 1)};  // last: too short to draw
  seeds.objects = {object, object};

  const auto markers = prediction_ml::toPredictionMarkers(seeds);

  ASSERT_EQ(markers.markers.size(), 5U);  // DELETEALL + 2 drawable paths x 2 objects
  EXPECT_EQ(markers.markers[0].action, Marker::DELETEALL);
  for (std::size_t i = 1; i < markers.markers.size(); ++i) {
    const auto & line = markers.markers[i];
    EXPECT_EQ(line.type, Marker::LINE_STRIP);
    EXPECT_EQ(line.header.frame_id, "lidar_cc");
    EXPECT_EQ(line.header.stamp.sec, 42);
    EXPECT_EQ(line.id, static_cast<int>(i - 1));  // unique within the namespace
    EXPECT_EQ(line.points.size(), 15U);
  }
  // The 0.9 path is skipped (one pose), so 0.6 is the best drawn path of each object.
  const auto & other = markers.markers[1];
  const auto & best = markers.markers[2];
  EXPECT_GT(best.scale.x, other.scale.x);
  EXPECT_FLOAT_EQ(best.color.a, 1.0F);
  EXPECT_LT(other.color.a, best.color.a);
  EXPECT_LT(best.color.r, other.color.r);  // green vs yellow
}

TEST(PredictionMarkers, EmptySeedsOnlyClear)
{
  const auto markers = prediction_ml::toPredictionMarkers(world_model_msgs::msg::WorldObjectArray{});
  ASSERT_EQ(markers.markers.size(), 1U);
  EXPECT_EQ(markers.markers[0].action, visualization_msgs::msg::Marker::DELETEALL);
}
