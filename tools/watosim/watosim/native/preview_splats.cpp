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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

struct Projected
{
  float z, u, v, xx, xy, yy;
  int l, t, r, b;
  const float * a;
};

static float quad(const float * c, const float * a, const float * b)
{
  float q = 0;
  for (int i = 0; i < 3; i++) q += a[i] * (c[3 * i] * b[0] + c[3 * i + 1] * b[1] + c[3 * i + 2] * b[2]);
  return q;
}

// Camera to world transform, positive forward optical Z, pixel coordinates at
// centres.
template <bool layers>
static void render(
  const float * p,
  int n,
  const float * cam,
  const float * k,
  int w,
  int h,
  float * out,
  const float * gate,
  float * prefix)
{
  std::vector<Projected> data;
  data.reserve(n / 2);
  for (int i = 0; i < n; i++, p += 16) {
    if (p[3] < .004f) continue;
    const float x = p[0] - cam[3], y = p[1] - cam[7], z = p[2] - cam[11];
    const float d = x * cam[2] + y * cam[6] + z * cam[10];
    if (d < .6f || d > 480) continue;
    float inv = 1 / d;
    float sx = (x * cam[0] + y * cam[4] + z * cam[8]) * inv;
    float sy = (x * cam[1] + y * cam[5] + z * cam[9]) * inv;
    float u = k[0] * sx + k[2] - .5f, v = k[4] * sy + k[5] - .5f;
    if (u < -w || u > 2 * w || v < -h || v > 2 * h) continue;
    float du[3], dv[3];
    for (int j = 0; j < 3; j++) {
      du[j] = (cam[4 * j] - sx * cam[4 * j + 2]) * k[0] * inv;
      dv[j] = (cam[4 * j + 1] - sy * cam[4 * j + 2]) * k[4] * inv;
    }
    float a = quad(p + 4, du, du) + .3f, b = quad(p + 4, du, dv), c = quad(p + 4, dv, dv) + .3f;
    float rx = 3.1f * std::sqrt(a), ry = 3.1f * std::sqrt(c), det = a * c - b * b;
    if (u + rx < 0 || u - rx >= w || v + ry < 0 || v - ry >= h || det <= 0) continue;
    data.push_back(
      {d,
       u,
       v,
       c * (-.5f / det),
       b / det,
       a * (-.5f / det),
       static_cast<int>(std::max(0.f, u - rx)),
       static_cast<int>(std::max(0.f, v - ry)),
       static_cast<int>(std::min(static_cast<float>(w), u + rx + 1)),
       static_cast<int>(std::min(static_cast<float>(h), v + ry + 1)),
       p});
  }
  std::sort(data.begin(), data.end(), [](const Projected & a, const Projected & b) { return a.z < b.z; });
  for (auto & p : data) {
    for (int j = p.t; j < p.b; j++) {
      float y = j - p.v, yy = p.yy * y * y, xy = p.xy * y;
      float * pixel = out + (j * w + p.l) * 5;
      for (int i = p.l; i < p.r; i++, pixel += 5) {
        if (pixel[3] > .998f) continue;
        float x = i - p.u, power = (p.xx * x + xy) * x + yy;
        if (power < -5.55f) continue;
        float alpha = std::min(.999f, p.a[3] * std::exp(power));
        if (alpha < .00392f) continue;
        float weight = (1.f - pixel[3]) * alpha;
        pixel[0] += weight * p.a[13];
        pixel[1] += weight * p.a[14];
        pixel[2] += weight * p.a[15];
        pixel[3] += weight;
        pixel[4] += p.z * weight;
        if constexpr (layers) {
          // Front-to-back order lets us snapshot the premultiplied foreground
          // before each of four measured mesh depths. Missing rays use z = 0.
          int first = 4 * (j * w + i);
          for (int r = first; r < first + 4; ++r)
            if (p.z < gate[r]) std::copy_n(pixel, 5, prefix + 5 * r);
        }
      }
    }
  }
  for (int i = 0; i < w * h; i++)
    if (out[5 * i + 3] > 0) out[5 * i + 4] /= out[5 * i + 3];
}

extern "C" void draw(const float * p, int n, const float * cam, const float * k, int w, int h, float * out)
{
  render<false>(p, n, cam, k, w, h, out, nullptr, nullptr);
}

extern "C" void draw_layers(
  const float * p,
  int n,
  const float * cam,
  const float * k,
  int w,
  int h,
  float * out,
  const float * gate,
  float * prefix)
{
  render<true>(p, n, cam, k, w, h, out, gate, prefix);
}
