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

#include "eidos/plugins/visualization/factor_graph_visualization.hpp"

#include <gtsam/inference/Symbol.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"

namespace eidos
{

// Deterministic color from plugin name
static std_msgs::msg::ColorRGBA pluginColor(const std::string & name, float alpha)
{
  static const float palette[][3] = {
    {0.0f, 1.0f, 1.0f},  // cyan
    {1.0f, 0.0f, 1.0f},  // magenta
    {1.0f, 1.0f, 0.0f},  // yellow
    {1.0f, 0.5f, 0.0f},  // orange
    {0.5f, 0.0f, 1.0f},  // purple
    {0.0f, 1.0f, 0.5f},  // spring green
    {1.0f, 0.3f, 0.3f},  // salmon
    {0.3f, 0.7f, 1.0f},  // light blue
  };
  static constexpr int n = sizeof(palette) / sizeof(palette[0]);
  std_msgs::msg::ColorRGBA c;
  c.a = alpha;
  if (name.empty()) {
    c.r = 0.5f;
    c.g = 0.5f;
    c.b = 0.5f;
    return c;
  }
  size_t h = std::hash<std::string>{}(name);
  c.r = palette[h % n][0];
  c.g = palette[h % n][1];
  c.b = palette[h % n][2];
  return c;
}

void FactorGraphVisualization::onInitialize()
{
  std::string prefix = name_;

  const std::string topic = declareParameterOnce(node_, prefix + ".topic", "slam/visualization/factor_graph");
  params_.state_scale = declareParameterOnce(node_, prefix + ".state_scale", 1.0);
  params_.line_width = declareParameterOnce(node_, prefix + ".line_width", 0.5);
  publish_rate_ = declareParameterOnce(node_, prefix + ".publish_rate", 1.0);
  const std::string mode = declareParameterOnce(node_, prefix + ".mode", "full");
  params_.window_radius = declareParameterOnce(node_, prefix + ".window_radius", 50.0);
  params_.show_labels = declareParameterOnce(node_, prefix + ".show_labels", false);
  full_refresh_period_ = declareParameterOnce(node_, prefix + ".full_refresh_period", 10.0);
  node_->get_parameter("frames.map", params_.frame_id);

  params_.windowed = (mode == "windowed");
  if (mode != "full" && mode != "windowed") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown mode '%s' (expected full or windowed), using full",
      name_.c_str(),
      mode.c_str());
  }
  if (params_.windowed && params_.window_radius <= 0.0) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] window_radius %.2f must be > 0 in windowed mode, using full",
      name_.c_str(),
      params_.window_radius);
    params_.windowed = false;
  }

  pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(topic, 1);

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] initialized (mode=%s, labels=%s, full refresh every %.1f s)",
    name_.c_str(),
    params_.windowed ? "windowed" : "full",
    params_.show_labels ? "on" : "off",
    full_refresh_period_);
}

void FactorGraphVisualization::onActivate()
{
  pub_->on_activate();
  reset_requested_ = true;  // the render timer already runs; render() resets its own state
}

void FactorGraphVisualization::onDeactivate()
{
  pub_->on_deactivate();
}

visualization_msgs::msg::MarkerArray FactorGraphVisualization::buildMarkers(
  const gtsam::Values & values,
  const std::map<gtsam::Key, std::string> & key_owners,
  const std::vector<MapManager::Edge> & edges,
  const std::vector<gtsam::Key> & gps_keys,
  const MarkerParams & params,
  const rclcpp::Time & stamp)
{
  std::unordered_map<gtsam::Key, gtsam::Point3> positions;
  gtsam::Key newest = 0;
  bool have_newest = false;
  for (const auto & kv : values) {
    gtsam::Symbol sym(kv.key);
    if (sym.chr() != 'x') continue;
    try {
      positions[kv.key] = values.at<gtsam::Pose3>(kv.key).translation();
    } catch (...) {
      continue;
    }
    if (!have_newest || sym.index() > gtsam::Symbol(newest).index()) {
      newest = kv.key;
      have_newest = true;
    }
  }

  // States drawn this render: all of them, or those within the window around the newest state.
  std::unordered_set<gtsam::Key> drawn;
  if (params.windowed && have_newest) {
    const gtsam::Point3 center = positions.at(newest);
    for (const auto & [key, pos] : positions) {
      if ((pos - center).norm() <= params.window_radius) drawn.insert(key);
    }
  } else {
    for (const auto & kv : positions) drawn.insert(kv.first);
  }

  auto makeMarker = [&](const std::string & ns, int id, int32_t type) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = params.frame_id;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.lifetime = rclcpp::Duration(0, 0);
    return m;
  };
  auto toPoint = [](const gtsam::Point3 & p) {
    geometry_msgs::msg::Point pt;
    pt.x = p.x();
    pt.y = p.y();
    pt.z = p.z();
    return pt;
  };
  auto ownerOf = [&](gtsam::Key key) {
    auto it = key_owners.find(key);
    return it != key_owners.end() ? it->second : std::string();
  };

  const std::size_t chunk = std::max<std::size_t>(params.chunk_size, 1);
  // Chunk of a state, and of an edge by its newer end. It depends only on the key index, so a state or
  // edge never changes chunk.
  auto chunkOf = [&](gtsam::Key key) { return static_cast<int>(gtsam::Symbol(key).index() / chunk); };
  auto labelId = [](gtsam::Key key) { return static_cast<int>(gtsam::Symbol(key).index()); };
  visualization_msgs::msg::MarkerArray markers;
  std::vector<visualization_msgs::msg::Marker> labels;

  // State spheres, colored by owner plugin.
  std::vector<gtsam::Key> drawn_sorted(drawn.begin(), drawn.end());
  std::sort(drawn_sorted.begin(), drawn_sorted.end());
  for (std::size_t first = 0; first < drawn_sorted.size();) {
    const int id = chunkOf(drawn_sorted[first]);
    auto states = makeMarker("states", id, visualization_msgs::msg::Marker::SPHERE_LIST);
    states.scale.x = params.state_scale;
    states.scale.y = params.state_scale;
    states.scale.z = params.state_scale;
    for (; first < drawn_sorted.size() && chunkOf(drawn_sorted[first]) == id; first++) {
      const gtsam::Key key = drawn_sorted[first];
      const auto & pos = positions.at(key);
      const std::string owner = ownerOf(key);
      states.points.push_back(toPoint(pos));
      states.colors.push_back(pluginColor(owner, 0.8f));

      if (params.show_labels) {
        // Owner initial + state index, e.g. "L0"
        auto label = makeMarker("state_labels", labelId(key), visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        label.pose.position = toPoint(pos);
        label.pose.position.z += params.state_scale * 1.2;
        label.scale.z = params.state_scale * 0.6;
        label.color.r = 1.0f;
        label.color.g = 1.0f;
        label.color.b = 1.0f;
        label.color.a = 1.0f;
        label.text =
          (owner.empty() ? "?" : std::string(1, std::toupper(owner[0]))) + std::to_string(gtsam::Symbol(key).index());
        labels.push_back(std::move(label));
      }
    }
    markers.markers.push_back(std::move(states));
  }

  // GPS-constrained states: larger magenta spheres, in lists of chunk_size.
  std::vector<gtsam::Key> gps_drawn;
  for (gtsam::Key key : gps_keys) {
    if (drawn.count(key)) gps_drawn.push_back(key);
  }
  std::sort(gps_drawn.begin(), gps_drawn.end());
  gps_drawn.erase(std::unique(gps_drawn.begin(), gps_drawn.end()), gps_drawn.end());
  for (std::size_t first = 0; first < gps_drawn.size(); first += chunk) {
    auto gps = makeMarker("gps_factors", static_cast<int>(first / chunk), visualization_msgs::msg::Marker::SPHERE_LIST);
    gps.scale.x = params.state_scale * 1.5;
    gps.scale.y = params.state_scale * 1.5;
    gps.scale.z = params.state_scale * 1.5;
    gps.color.r = 0.8f;
    gps.color.g = 0.2f;
    gps.color.b = 0.8f;
    gps.color.a = 0.8f;
    const std::size_t last = std::min(first + chunk, gps_drawn.size());
    for (std::size_t i = first; i < last; i++) {
      const auto & pos = positions.at(gps_drawn[i]);
      gps.points.push_back(toPoint(pos));

      if (params.show_labels) {
        auto label = makeMarker("gps_labels", labelId(gps_drawn[i]), visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
        label.pose.position = toPoint(pos);
        label.pose.position.z += params.state_scale * 2.0;
        label.scale.z = params.state_scale * 0.5;
        label.color.r = 0.8f;
        label.color.g = 0.2f;
        label.color.b = 0.8f;
        label.color.a = 1.0f;
        label.text = "GPS";
        labels.push_back(std::move(label));
      }
    }
    markers.markers.push_back(std::move(gps));
  }

  // Edges between states, colored by owner plugin, in the chunk of their newer end: the edges of a new
  // state or loop closure only change that chunk.
  struct Segment
  {
    gtsam::Key newer;
    gtsam::Key older;
    const MapManager::Edge * edge;
  };

  std::vector<Segment> segments;
  segments.reserve(edges.size());
  for (const auto & edge : edges) {
    if (!positions.count(edge.a) || !positions.count(edge.b)) continue;
    if (!drawn.count(edge.a) && !drawn.count(edge.b)) continue;
    segments.push_back({std::max(edge.a, edge.b), std::min(edge.a, edge.b), &edge});
  }
  std::sort(segments.begin(), segments.end(), [](const Segment & l, const Segment & r) {
    return l.newer != r.newer ? l.newer < r.newer : l.older < r.older;
  });
  for (std::size_t first = 0; first < segments.size();) {
    const int id = chunkOf(segments[first].newer);
    auto lines = makeMarker("edges", id, visualization_msgs::msg::Marker::LINE_LIST);
    lines.scale.x = params.line_width;
    for (; first < segments.size() && chunkOf(segments[first].newer) == id; first++) {
      const auto & edge = *segments[first].edge;
      auto color = pluginColor(edge.owner, 0.7f);
      lines.points.push_back(toPoint(positions.at(edge.a)));
      lines.points.push_back(toPoint(positions.at(edge.b)));
      lines.colors.push_back(color);
      lines.colors.push_back(color);
    }
    markers.markers.push_back(std::move(lines));
  }

  for (auto & label : labels) markers.markers.push_back(std::move(label));
  return markers;
}

namespace
{

bool near(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b, double tolerance)
{
  return std::abs(a.x - b.x) <= tolerance && std::abs(a.y - b.y) <= tolerance && std::abs(a.z - b.z) <= tolerance;
}

/// Same marker as far as a viewer can tell: points and position within tolerance, the rest equal.
bool sameMarker(const visualization_msgs::msg::Marker & a, const visualization_msgs::msg::Marker & b, double tolerance)
{
  if (
    a.type != b.type || a.action != b.action || a.header.frame_id != b.header.frame_id || a.text != b.text ||
    a.scale != b.scale || a.color != b.color || a.colors != b.colors || a.pose.orientation != b.pose.orientation ||
    a.points.size() != b.points.size() || a.lifetime != b.lifetime || a.frame_locked != b.frame_locked)
  {
    return false;
  }
  if (!near(a.pose.position, b.pose.position, tolerance)) return false;
  for (std::size_t i = 0; i < a.points.size(); i++) {
    if (!near(a.points[i], b.points[i], tolerance)) return false;
  }
  return true;
}

}  // namespace

double FactorGraphVisualization::moveTolerance(const MarkerParams & params)
{
  return std::max(0.0, kMoveToleranceRatio * params.state_scale);
}

visualization_msgs::msg::MarkerArray FactorGraphVisualization::MarkerDiff::update(
  const visualization_msgs::msg::MarkerArray & markers, bool refresh, double tolerance)
{
  visualization_msgs::msg::MarkerArray out;
  std::map<std::pair<std::string, int32_t>, visualization_msgs::msg::Marker> now;

  if (refresh) {
    // Clears whatever the viewer still shows.
    visualization_msgs::msg::Marker delete_all;
    delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
    out.markers.push_back(delete_all);
  }
  for (const auto & m : markers.markers) {
    auto id = std::make_pair(m.ns, m.id);
    auto it = sent_.find(id);
    if (refresh || it == sent_.end() || !sameMarker(it->second, m, tolerance)) {
      out.markers.push_back(m);
      now.emplace(std::move(id), m);
    } else {
      // Keep what the viewer has, so that small moves never add up beyond the tolerance.
      now.emplace(std::move(id), std::move(it->second));
    }
  }
  if (!refresh) {
    for (const auto & [id, m] : sent_) {
      if (now.count(id)) continue;
      visualization_msgs::msg::Marker del;
      del.header = m.header;
      del.ns = id.first;
      del.id = id.second;
      del.action = visualization_msgs::msg::Marker::DELETE;
      if (!markers.markers.empty()) del.header.stamp = markers.markers.front().header.stamp;
      out.markers.push_back(std::move(del));
    }
  }
  sent_ = std::move(now);
  return out;
}

void FactorGraphVisualization::render(const gtsam::Values & optimized_values)
{
  if (!pub_->is_activated()) return;

  if (reset_requested_.exchange(false)) {
    diff_.clear();
    refresh_pending_ = true;
    last_subscription_count_ = 0;
  }

  // Nothing to do without subscribers. A subscriber that joins gets the whole graph: the refresh stays
  // pending until a publish, so a throttled render does not lose it.
  const std::size_t subscriptions = pub_->get_subscription_count();
  if (subscriptions > last_subscription_count_) refresh_pending_ = true;
  last_subscription_count_ = subscriptions;
  if (subscriptions == 0) {
    diff_.clear();
    refresh_pending_ = true;
    return;
  }

  // 10 % slack, because the jitter of the render timer would otherwise drop every other render. A clock
  // that jumped back (bag restart) does not block publishing.
  auto now = node_->now();
  const double since_last = (now - last_publish_time_).seconds();
  if (publish_rate_ > 0.0 && since_last >= 0.0 && since_last < 0.9 / publish_rate_) return;
  last_publish_time_ = now;

  // The whole graph now and then, for viewers that joined behind an existing subscription (e.g. a Foxglove
  // bridge) or lost a message.
  const double since_refresh = (now - last_refresh_time_).seconds();
  const bool refresh = refresh_pending_ || full_refresh_period_ <= 0.0 || since_refresh < 0.0 ||
                       since_refresh >= 0.9 * full_refresh_period_;

  auto key_owners = map_manager_->getKeyOwners();
  auto edges = map_manager_->getEdges();
  auto gps_keys = map_manager_->getKeysWithData("gps_factor/position");

  auto msg = diff_.update(
    buildMarkers(optimized_values, key_owners, edges, gps_keys, params_, now), refresh, moveTolerance(params_));
  if (refresh) {
    refresh_pending_ = false;
    last_refresh_time_ = now;
  }
  if (!msg.markers.empty()) pub_->publish(msg);
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::FactorGraphVisualization, eidos::VisualizationPlugin)
