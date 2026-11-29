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

#ifndef BEHAVIOUR_MSGS__EXECUTION_GATE_HPP_
#define BEHAVIOUR_MSGS__EXECUTION_GATE_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <set>
#include <string>

#include "behaviour_msgs/msg/execution_authority.hpp"

namespace behaviour_msgs
{
// Shared by existing planners and trajectory consumers. Receipt time alone never
// refreshes source evidence. A process restart starts held and retires prior sessions.
class ExecutionGate
{
public:
  using Steady = std::chrono::steady_clock;

  explicit ExecutionGate(bool require_initial_hold = false)
  : require_initial_hold_(require_initial_hold)
  {}

  static int64_t stamp(const builtin_interfaces::msg::Time & value)
  {
    return static_cast<int64_t>(value.sec) * 1000000000LL + value.nanosec;
  }

  static bool fresh(int64_t source, int64_t now, int64_t max_age = 500000000LL)
  {
    return source > 0 && source <= now && now - source <= max_age;
  }

  bool update(const msg::ExecutionAuthority & incoming, int64_t now, Steady::time_point received = Steady::now())
  {
    if (
      incoming.session.empty() || incoming.epoch == 0 || incoming.sequence == 0 ||
      !fresh(stamp(incoming.header.stamp), now))
    {
      return false;
    }
    bool reset = !authority_;
    if (authority_) {
      if (incoming.session != authority_->session) {
        if (
          !incoming.hold || retired_.count(incoming.session) ||
          (stamp(incoming.header.stamp) < stamp(authority_->header.stamp) && stamp(authority_->header.stamp) <= now))
        {
          return false;
        }
        retired_.insert(authority_->session);
        reset = true;
      } else if (
        incoming.epoch < authority_->epoch ||
        (incoming.epoch == authority_->epoch && (incoming.sequence <= authority_->sequence ||
                                                 incoming.constraint_generation < authority_->constraint_generation ||
                                                 incoming.route_revision < authority_->route_revision ||
                                                 stamp(incoming.header.stamp) < stamp(authority_->header.stamp))))
      {
        return false;
      }
      reset = reset || incoming.epoch != authority_->epoch || incoming.route_revision != authority_->route_revision ||
              (authority_->hold && !incoming.hold) ||
              incoming.constraint_generation != authority_->constraint_generation;
    }
    if (!authority_ && require_initial_hold_ && !incoming.hold) {
      return false;  // Restart must first reconcile hold, even if a moving heartbeat is latched.
    }
    if (reset) {
      minimum_sequence_ = incoming.sequence;
    }
    if (
      !authority_ || stamp(incoming.header.stamp) != stamp(authority_->header.stamp) ||
      incoming.session != authority_->session || incoming.epoch != authority_->epoch)
    {
      source_advanced_ = received;
    }
    authority_ = incoming;
    received_ = received;
    return true;
  }

  bool live(int64_t now, Steady::time_point received = Steady::now()) const
  {
    return authority_ && fresh(stamp(authority_->header.stamp), now) && received >= received_ &&
           received - received_ <= std::chrono::milliseconds(750) &&
           received - source_advanced_ <= std::chrono::milliseconds(750);
  }

  bool permits(
    const std::string & session,
    uint64_t epoch,
    uint64_t revision,
    uint64_t constraint_generation,
    uint64_t sequence,
    int64_t source,
    int64_t now,
    Steady::time_point received = Steady::now()) const
  {
    return live(now, received) && !authority_->hold && session == authority_->session && epoch == authority_->epoch &&
           revision == authority_->route_revision && constraint_generation == authority_->constraint_generation &&
           sequence >= minimum_sequence_ && sequence <= authority_->sequence && fresh(source, now, 1000000000LL);
  }

  const std::optional<msg::ExecutionAuthority> & authority() const
  {
    return authority_;
  }

private:
  std::optional<msg::ExecutionAuthority> authority_;
  Steady::time_point received_{};
  Steady::time_point source_advanced_{};
  uint64_t minimum_sequence_{0};
  std::set<std::string> retired_;
  bool require_initial_hold_;
};
}  // namespace behaviour_msgs

#endif  // BEHAVIOUR_MSGS__EXECUTION_GATE_HPP_
