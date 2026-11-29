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

#include <vector>

#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "lanelets/lanelets_core.hpp"

#include <semvecnet/polyline-postprocessing.hpp>

namespace wato::perception::lanelets
{

visualization_msgs::msg::MarkerArray makePolylineMarkers(
  const std::vector<semvecnet::postprocessing::Polyline> & polylines,
  const std_msgs::msg::Header & map_header,
  const Matrix4 & ego_to_map);

cv::Mat renderSemVecNetPreview(
  const cv::Mat & semantic_rgb, const std::vector<semvecnet::postprocessing::Polyline> & polylines);

}  // namespace wato::perception::lanelets
