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

#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace eidos
{

/**
 * @brief Declare a ROS parameter unless it is already declared, and return its value.
 *
 * Plain declare_parameter() throws on a parameter that an earlier configure declared (lifecycle
 * cleanup -> configure, or a retry). Plugins are created anew by every configure, so they must declare
 * their parameters with this in onInitialize().
 *
 * @param node Raw or shared pointer to an rclcpp / rclcpp_lifecycle node.
 * @param name Fully qualified parameter name.
 * @param default_value Value used when the parameter has no override.
 */
template <typename NodeT, typename ParameterT>
ParameterT declareParameterOnce(const NodeT & node, const std::string & name, const ParameterT & default_value)
{
  if (!node->has_parameter(name)) return node->declare_parameter(name, default_value);
  return node->get_parameter(name).template get_value<ParameterT>();
}

/// @brief String-literal overload of declareParameterOnce(); returns std::string.
template <typename NodeT>
std::string declareParameterOnce(const NodeT & node, const std::string & name, const char * default_value)
{
  return declareParameterOnce(node, name, std::string(default_value));
}

/**
 * @brief Check a list of noise values (variances or standard deviations) read from a parameter.
 *
 * @param name Parameter name, for the message.
 * @param values The values read.
 * @param expected_size Required number of entries.
 * @param layout Order and unit of the entries, for the message (e.g.
 *        "[x, y, z, roll, pitch, yaw] variances in m^2 and rad^2").
 * @throws std::invalid_argument unless values has expected_size entries, each finite and > 0.
 */
inline void validateNoiseValues(
  const std::string & name, const std::vector<double> & values, std::size_t expected_size, const std::string & layout)
{
  if (values.size() != expected_size) {
    throw std::invalid_argument(
      name + " must have " + std::to_string(expected_size) + " entries (" + layout + "), got " +
      std::to_string(values.size()));
  }
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (!std::isfinite(values[i]) || values[i] <= 0.0) {
      throw std::invalid_argument(
        name + "[" + std::to_string(i) + "] = " + std::to_string(values[i]) + " must be finite and > 0 (" + layout +
        ")");
    }
  }
}

/**
 * @brief declareParameterOnce() for a noise vector, checked with validateNoiseValues().
 *
 * Call it from onInitialize(): PluginRegistry turns the exception into a configure failure that names
 * the parameter, instead of a malformed noise model surfacing later as a GTSAM error.
 *
 * @param default_value Default values; also fixes the required size.
 * @param layout Order and unit of the entries, for the error message.
 * @throws std::invalid_argument if the configured value is malformed.
 */
template <typename NodeT>
std::vector<double> declareNoiseParameter(
  const NodeT & node, const std::string & name, const std::vector<double> & default_value, const std::string & layout)
{
  auto values = declareParameterOnce(node, name, default_value);
  validateNoiseValues(name, values, default_value.size(), layout);
  return values;
}

/// @brief Configured parameters that nothing declared, split by what they most likely are.
struct UnusedParameters
{
  std::vector<std::string> unknown;  ///< Keys of no unloaded plugin block: misspelled or obsolete.
  std::map<std::string, std::size_t> unloaded_blocks;  ///< Configured plugin block not loaded -> its key count.
};

/**
 * @brief Split the configured parameters that nothing declared.
 *
 * A block `<name>.*` whose `<name>.plugin` is configured but that no plugin list loads is expected to
 * go unused; every other key is most likely misspelled or obsolete.
 * @param unused Configured parameter names that are not declared.
 * @param loaded_plugins Names of the loaded plugins (their blocks are never "unloaded").
 */
inline UnusedParameters classifyUnusedParameters(
  const std::vector<std::string> & unused, const std::set<std::string> & loaded_plugins)
{
  static const std::string kPluginKey = ".plugin";
  std::set<std::string> blocks;
  for (const auto & key : unused) {
    if (key.size() <= kPluginKey.size()) continue;
    const std::size_t at = key.size() - kPluginKey.size();
    if (key.compare(at, kPluginKey.size(), kPluginKey) != 0 || key.find('.') != at) continue;
    const std::string block = key.substr(0, at);
    if (!loaded_plugins.count(block)) blocks.insert(block);
  }
  UnusedParameters result;
  for (const auto & key : unused) {
    const auto dot = key.find('.');
    const std::string block = dot == std::string::npos ? std::string() : key.substr(0, dot);
    if (!block.empty() && blocks.count(block)) {
      ++result.unloaded_blocks[block];
    } else {
      result.unknown.push_back(key);
    }
  }
  return result;
}

}  // namespace eidos
