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

#include <lanelet2_core/primitives/Lanelet.h>

#include <vector>

#include "lanelets/lanelets_core.hpp"

#include <semvecnet/polyline-postprocessing.hpp>

namespace wato::perception::lanelets
{

// Makes one lanelet per predicted centerline that has a boundary or divider on both sides.
// Takes polylines in SemVecNet's model frame and returns geometry in the map frame.
lanelet::Lanelets generateLanelets(
  const std::vector<semvecnet::postprocessing::Polyline> & polylines, const Matrix4 & ego_to_map);

}  // namespace wato::perception::lanelets
