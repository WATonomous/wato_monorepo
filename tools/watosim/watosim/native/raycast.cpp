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

// Independent ray per azimuth/elevation, closest opaque return in the sensor frame.
// Inputs are packed doubles: unit rays (N,3), oriented boxes (M,7)
// [x, y, cos(yaw), sin(yaw), half length, half width, height].
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace
{
inline bool clip(double origin, double direction, double extent, double & lo, double & hi)
{
  if (std::abs(direction) < 1e-12) return std::abs(origin) <= extent;
  double t0 = (-extent - origin) / direction, t1 = (extent - origin) / direction;
  if (t0 > t1) std::swap(t0, t1);
  lo = std::max(lo, t0);
  hi = std::min(hi, t1);
  return hi >= lo;
}
}  // namespace

extern "C" void wato_ranges(
  const double * rays, std::size_t n, const double * boxes, std::size_t m, double height, double range, double * out)
{
  for (std::size_t i = 0; i < n; ++i) {
    auto d = rays + 3 * i;
    double t = d[2] < -1e-12 ? std::min(range, -height / d[2]) : range;
    for (std::size_t j = 0; j < m; ++j) {
      auto b = boxes + 7 * j;
      double lo = 0, hi = t;
      if (
        clip(-b[0] * b[2] - b[1] * b[3], d[0] * b[2] + d[1] * b[3], b[4], lo, hi) &&
        clip(b[0] * b[3] - b[1] * b[2], -d[0] * b[3] + d[1] * b[2], b[5], lo, hi) &&
        clip(height - b[6] / 2, d[2], b[6] / 2, lo, hi))
        t = lo;
    }
    out[i] = t;
  }
}
