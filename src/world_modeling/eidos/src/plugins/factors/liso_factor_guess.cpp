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

// The part of LisoFactor that predicts the motion between two scans: attitude of the first scan, IMU and odometry
// samples, and the waits for them.

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>

#include "eidos/plugins/factors/liso_factor.hpp"

namespace eidos
{

constexpr double kGuessOdomRateWindow = 0.1;  // s; the odometry's latest rate is taken over this long
constexpr double kGyroUncoveredWarn = 0.05;  // s of a guess interval without IMU samples that is logged
// tick_mode on_data: how often a scan waiting for a sample re-reads ROS time, how long (s of wall time) it waits
// while ROS time stands still (paused or finished bag), and how long at all (a sensor clock ahead of the host's)
constexpr std::chrono::milliseconds kSampleWaitPoll{5};
constexpr double kSampleWaitWallCap = 2.0;
constexpr double kSampleWaitWallMax = 10.0;

std::optional<gtsam::Rot3> LisoFactor::estimateAttitude(
  double t, const Eigen::Vector3d & gyro, const Eigen::Vector3d & accel)
{
  const bool first = !imu_warmup_complete_;
  if (warmup_.add(t, gyro, accel, std::nullopt, R_base_imu_)) {
    const gtsam::Rot3 attitude = warmup_.orientation();
    const auto source = warmup_.source();
    const bool moving = warmup_.moving();
    const double accel_norm = warmup_.accelNorm();
    // Windows follow each other, so a session started later gets a recent attitude. An estimate made while moving can
    // be tilted by the acceleration: it does not replace an earlier one.
    warmup_.reset();
    if (!first) return moving ? std::nullopt : std::make_optional(attitude);
    if (moving) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[%s] the IMU was not still for initialization.max_still_wait %.1f s: roll and pitch were estimated while "
        "moving (%s)",
        name_.c_str(),
        imu_max_still_wait_,
        source == liso::ImuWarmup::Source::kAccelerometer
          ? "accelerometer while near 1 g and not turning; sustained acceleration can tilt it by a few degrees"
          : "assumed level");
    }
    if (source == liso::ImuWarmup::Source::kLevel) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[%s] IMU reports no orientation and its acceleration (|a| = %.2f m/s^2) does not contain gravity: "
        "roll and pitch start at 0",
        name_.c_str(),
        accel_norm);
    }
    return attitude;
  }
  if (first) {
    const std::string status =
      warmup_.status() + "; IMU reports no orientation, roll/pitch will come from the accelerometer";
    const bool blocked = warmup_.count() >= warmup_.samples();
    {
      std::lock_guard lock(warmup_status_mtx_);
      warmup_status_ = status;
      warmup_blocked_ = blocked;
    }
    if (blocked) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000, "[%s] IMU warmup: %s", name_.c_str(), status.c_str());
    }
  }
  return std::nullopt;
}

gtsam::Rot3 LisoFactor::attitudeAt(double t)
{
  std::lock_guard lock(imu_mtx_);
  for (auto it = imu_buffer_.rbegin(); it != imu_buffer_.rend(); ++it) {
    if (it->t <= t && it->attitude) return *it->attitude;
  }
  return initial_gravity_orientation_;
}

const char * LisoFactor::toString(GuessSource source)
{
  switch (source) {
    case GuessSource::kGyro:
      return "gyro only";
    case GuessSource::kVelocity:
      return "velocity";
    case GuessSource::kOdometry:
      return "odometry";
    case GuessSource::kNone:
      break;
  }
  return "none";
}

gtsam::Pose3 LisoFactor::predictMotion(double t0, double t1, GuessSource & source, liso::ImuMotion & imu)
{
  // Through an IMU dropout the rotation continues at the angular velocity of the last matches: a turn would otherwise
  // be lost from the guess
  const Eigen::Vector3d * fallback_rate =
    velocity_filter_.hasVelocity() ? &velocity_filter_.angularVelocity() : nullptr;
  {
    std::lock_guard lock(imu_mtx_);
    imu = liso::integrateMotion(imu_buffer_, t0, t1, kMaxImuGap, velocity_filter_.velocity(), fallback_rate);
  }
  if (!velocity_filter_.hasVelocity()) {
    // From an unknown velocity the acceleration alone is no motion
    imu.motion = gtsam::Pose3(imu.motion.rotation(), gtsam::Point3(0, 0, 0));
    imu.velocity.setZero();
  }
  if (imu.uncovered >= kGyroUncoveredWarn) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] no IMU samples for %.2f s of the %.2f s since the last match: rotation guess there %s",
      name_.c_str(),
      imu.uncovered,
      t1 - t0,
      fallback_rate ? "from the angular velocity of the last matches"
                    : "assumed zero (no matched angular velocity yet)");
  }
  if (!guess_odom_topic_.empty()) {
    gtsam::Pose3 rel;
    OdometryBuffer::Status status;
    {
      std::lock_guard lock(guess_odom_mtx_);
      status = liso::odometryMotion(guess_odom_, t0, t1, kGuessOdomMaxExtrapolation, kGuessOdomRateWindow, rel);
    }
    if (status == OdometryBuffer::Status::kOk) {
      source = GuessSource::kOdometry;
      return gtsam::Pose3(imu.motion.rotation(), rel.translation());
    }
  }
  source = velocity_filter_.hasVelocity() ? GuessSource::kVelocity : GuessSource::kGyro;
  return imu.motion;
}

void LisoFactor::guessOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!msg->child_frame_id.empty() && msg->child_frame_id != base_link_frame_) {
    RCLCPP_WARN_ONCE(
      node_->get_logger(),
      "[%s] guess.odom_topic %s is for frame '%s', used as if it were %s",
      name_.c_str(),
      guess_odom_topic_.c_str(),
      msg->child_frame_id.c_str(),
      base_link_frame_.c_str());
  }
  const auto & p = msg->pose.pose;
  const gtsam::Pose3 pose(
    gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
    gtsam::Point3(p.position.x, p.position.y, p.position.z));
  const double t = rclcpp::Time(msg->header.stamp).seconds();
  double jumped_back = 0.0;
  {
    std::lock_guard lock(guess_odom_mtx_);
    if (!guess_odom_.empty() && t < guess_odom_.newest() - kClockJumpBack) {
      jumped_back = guess_odom_.newest() - t;
      guess_odom_.clear();
    }
    guess_odom_.push(t, pose);
  }
  guess_odom_cv_.notify_all();
  if (jumped_back > 0.0) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] guess.odom_topic time went back by %.2f s: buffer cleared",
      name_.c_str(),
      jumped_back);
  }
}

template <typename Newest>
void LisoFactor::waitForSampleOnData(
  std::mutex & mtx, std::condition_variable & cv, double scan_time, double max_gap, const char * what, Newest newest)
{
  if (!stepsOnData()) return;
  // The wall cap counts from the last time ROS time advanced, so that at a slow replay rate the wait ends in data
  // time, whatever wall time that takes
  const auto start = std::chrono::steady_clock::now();
  auto still_since = start;
  double last_now = node_->now().seconds();
  std::unique_lock lock(mtx);
  while (true) {
    if (!active_) return;  // stopSubmapWorker() notifies cv after clearing it
    const double now = node_->now().seconds();
    if (now != last_now) {
      last_now = now;
      still_since = std::chrono::steady_clock::now();
    }
    const auto wall = std::chrono::steady_clock::now();
    double waited = std::chrono::duration<double>(wall - still_since).count();
    if (std::chrono::duration<double>(wall - start).count() >= kSampleWaitWallMax) waited = kSampleWaitWallCap;
    // Only while the stream is live: in a dropout no sample is coming, and waiting would only slow every scan
    const auto state = liso::sampleWaitState(newest(), scan_time, now, waited, max_gap, kSampleWaitWallCap);
    if (state == liso::SampleWait::kWait) {
      cv.wait_for(lock, kSampleWaitPoll);
      continue;
    }
    if (state == liso::SampleWait::kDataDeadline || state == liso::SampleWait::kWallCap) {
      lock.unlock();
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        5000,
        "[%s] tick_mode on_data: no %s sample stamped at or after the scan arrived (%s); the prediction holds "
        "the newest one",
        name_.c_str(),
        what,
        state == liso::SampleWait::kWallCap ? "ROS time stood still for 2 s of wall time, or 10 s of wall time passed"
                                            : "ROS time is past the scan by the longest gap waited for");
    }
    return;
  }
}

void LisoFactor::waitForImuOnData(double scan_time)
{
  waitForSampleOnData(imu_mtx_, imu_cv_, scan_time, imu_wait_gap_, "IMU", [&]() -> std::optional<double> {
    if (imu_buffer_.empty()) return std::nullopt;
    return imu_buffer_.back().t;
  });
}

void LisoFactor::waitForGuessOdomOnData(double scan_time)
{
  if (guess_odom_topic_.empty()) return;  // not guess_odom_sub_: onCleanup() resets it while this may run
  waitForSampleOnData(
    guess_odom_mtx_,
    guess_odom_cv_,
    scan_time,
    guess_odom_wait_gap_,
    "guess.odom_topic",
    [&]() -> std::optional<double> {
      if (guess_odom_.empty()) return std::nullopt;
      return guess_odom_.newest();
    });
}

}  // namespace eidos
