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

#include <mutex>
#include <optional>

namespace eidos
{

/**
 * @brief Thread-safe slot for a gtsam::Pose3, for any number of writers and readers.
 *
 * Despite its name it uses a mutex, held only to copy one pose; contention is negligible at the 10-200 Hz
 * it is used at.
 */
class LockFreePose
{
public:
  /// A stored pose and the sensor time (s) it refers to, if its writer gave one.
  struct Stamped
  {
    gtsam::Pose3 pose;
    std::optional<double> stamp;
  };

  /**
   * @brief Store a pose (safe from any thread).
   * @param p The gtsam::Pose3 to store.
   * @param stamp Sensor time (s) the pose refers to, if known.
   */
  void store(const gtsam::Pose3 & p, std::optional<double> stamp = std::nullopt)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    pose_ = p;
    stamp_ = stamp;
    has_value_ = true;
  }

  /**
   * @brief Latest pose, or std::nullopt if none was stored since construction or clear().
   */
  std::optional<gtsam::Pose3> load() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!has_value_) return std::nullopt;
    return pose_;
  }

  /// @brief Latest pose with its stamp, as one consistent pair.
  std::optional<Stamped> loadStamped() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!has_value_) return std::nullopt;
    return Stamped{pose_, stamp_};
  }

  /// @brief Forget the stored pose.
  void clear()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    has_value_ = false;
  }

private:
  mutable std::mutex mtx_;
  gtsam::Pose3 pose_;
  std::optional<double> stamp_;
  bool has_value_ = false;
};

}  // namespace eidos
