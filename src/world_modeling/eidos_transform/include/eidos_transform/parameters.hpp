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

#include <string>

namespace eidos_transform
{

/**
 * @brief Declare a ROS parameter unless it is already declared, and return its value.
 *
 * Unlike declare_parameter it does not throw if the parameter was declared by an earlier configure (after a lifecycle
 * cleanup, or a retry after a failed one), which re-creates the EKF plugins but not the node.
 *
 * @param node Raw or shared pointer to an rclcpp / rclcpp_lifecycle node.
 */
template <typename NodeT, typename ParameterT>
ParameterT declareParameterOnce(const NodeT & node, const std::string & name, const ParameterT & default_value)
{
  if (!node->has_parameter(name)) return node->template declare_parameter<ParameterT>(name, default_value);
  return node->get_parameter(name).template get_value<ParameterT>();
}

}  // namespace eidos_transform
