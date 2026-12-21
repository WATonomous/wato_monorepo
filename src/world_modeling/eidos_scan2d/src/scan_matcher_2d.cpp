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

#include "eidos_scan2d/scan_matcher_2d.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace eidos::scan2d
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegree = 0.01745329251994329577;  // rad
constexpr std::uint8_t kHit = 100;
constexpr double kCovarianceResponseBand = 0.1;  // scores this close to the best enter the covariance
constexpr double kCheckpointSquaredDistance = 0.01;  // m^2: culling cuts the scan at checkpoints 10 cm apart
constexpr double kExpansionStep = 20.0 * kDegree;
constexpr int kExpansionPasses = 3;
constexpr int kOffGrid = std::numeric_limits<int>::min();  // beam offset that never hits the grid
constexpr double kMaxCell = 1e8;  // cell indices beyond this are treated as off the grid
// Size limits of a configuration, far above any real one. The default sequential grid has 1.7e7 cells and the default
// loop search 5.3e5 poses per pass (with the widest heading range).
constexpr double kMaxGridCells = 536870912.0;  // 2^29 cells (bytes) per grid
constexpr double kMaxHeadings = 3600.0;  // per pass
constexpr double kMaxPassPoses = 2e7;  // positions x headings of one pass
constexpr double kRatioTolerance = 1e-6;  // slack of the "must be an integer" checks

/// Angle in the closed interval [-pi, pi]; an angle already inside is returned unchanged.
double wrapAngle(double a)
{
  if (a >= -kPi && a <= kPi) return a;
  const double turn = 2.0 * kPi;
  if (a < -kPi) {
    if (a < -turn) a += std::floor(std::abs(a) / turn) * turn;
    while (a < -kPi) a += turn;
  } else {
    if (a > turn) a -= std::floor(a / turn) * turn;
    while (a > kPi) a -= turn;
  }
  return a;
}

/// `a` moved by whole turns to within pi of `reference`.
double nextTo(double a, double reference)
{
  while (a - reference < -kPi) a += 2.0 * kPi;
  while (a - reference > kPi) a -= 2.0 * kPi;
  return a;
}

bool finite(const Eigen::Vector2d & p)
{
  return std::isfinite(p.x()) && std::isfinite(p.y());
}

}  // namespace

double roundHalfAway(double v)
{
  return v >= 0.0 ? std::floor(v + 0.5) : std::ceil(v - 0.5);
}

int searchSteps(double half_extent, double step)
{
  return static_cast<int>(roundHalfAway(2.0 * half_extent / step)) + 1;
}

double distancePenalty(double squared_distance, const MatcherConfig & cfg)
{
  return std::max(1.0 - 0.2 * squared_distance / cfg.distance_variance_penalty, cfg.minimum_distance_penalty);
}

double anglePenalty(double angle, const MatcherConfig & cfg)
{
  return std::max(1.0 - 0.2 * angle * angle / cfg.angle_variance_penalty, cfg.minimum_angle_penalty);
}

void validateMatcherConfig(const MatcherConfig & cfg, const char * name)
{
  const auto fail = [name](const std::string & what) {
    throw std::invalid_argument(std::string(name) + " matcher: " + what);
  };
  const auto positive = [&fail](double v, const char * what) {
    if (!std::isfinite(v) || v <= 0.0) fail(std::string(what) + " must be finite and > 0, got " + std::to_string(v));
  };
  positive(cfg.search_space_dimension, "search space dimension");
  positive(cfg.search_space_resolution, "search space resolution");
  positive(cfg.range_threshold, "range threshold");
  positive(cfg.coarse_search_angle_offset, "coarse_search_angle_offset");
  positive(cfg.coarse_angle_resolution, "coarse_angle_resolution");
  positive(cfg.fine_search_angle_offset, "fine_search_angle_offset");
  positive(cfg.distance_variance_penalty, "distance_variance_penalty");
  positive(cfg.angle_variance_penalty, "angle_variance_penalty");
  const double res = cfg.search_space_resolution;
  // The blur kernel is defined for 0.5 to 10 cells of deviation (a small slack absorbs decimal parameters).
  const double slack = 1e-9 * res;
  if (
    !std::isfinite(cfg.smear_deviation) || cfg.smear_deviation < 0.5 * res - slack ||
    cfg.smear_deviation > 10.0 * res + slack)
  {
    fail(
      "smear deviation " + std::to_string(cfg.smear_deviation) + " must lie within 0.5 to 10 times the resolution " +
      std::to_string(res));
  }
  // The window must be an even number of cells wide, so that it has a centre cell and its coarse lattice (every
  // second cell) ends on both edges.
  const double cells = cfg.search_space_dimension / res;
  const double whole = roundHalfAway(cells);
  if (std::abs(cells - whole) > 1e-6 || std::fmod(whole, 2.0) != 0.0) {
    fail(
      "search space dimension / resolution must be an even integer, got " + std::to_string(cfg.search_space_dimension) +
      " / " + std::to_string(res));
  }
  // The penalty floors are score factors: above 1 they would raise scores, and the covariance uses the unclamped best.
  if (!std::isfinite(cfg.minimum_distance_penalty) || cfg.minimum_distance_penalty > 1.0) {
    fail("minimum_distance_penalty must be <= 1, got " + std::to_string(cfg.minimum_distance_penalty));
  }
  if (!std::isfinite(cfg.minimum_angle_penalty) || cfg.minimum_angle_penalty > 1.0) {
    fail("minimum_angle_penalty must be <= 1, got " + std::to_string(cfg.minimum_angle_penalty));
  }
  // The fine pass covers one coarse heading step in fine steps: with a ratio that is no integer its headings are
  // lopsided about the coarse result.
  const double fine_steps = cfg.coarse_angle_resolution / cfg.fine_search_angle_offset;
  if (!std::isfinite(fine_steps) || std::abs(fine_steps - roundHalfAway(fine_steps)) > kRatioTolerance * fine_steps) {
    fail(
      "coarse_angle_resolution / fine_search_angle_offset must be an integer, got " +
      std::to_string(cfg.coarse_angle_resolution) + " / " + std::to_string(cfg.fine_search_angle_offset));
  }
  // Sizes: the grid (window + 2 x range + blur border on each axis) and the poses of a pass. The coarse pass is the
  // largest with its heading range widened three times.
  const double side = whole + 1.0 + 2.0 * std::ceil(cfg.range_threshold / res) +
                      2.0 * (roundHalfAway(2.0 * cfg.smear_deviation / res) + 1.0);
  if (!std::isfinite(side) || side * side > kMaxGridCells) {
    fail(
      "grid too large: range threshold " + std::to_string(cfg.range_threshold) + " m at resolution " +
      std::to_string(res) + " m needs " + std::to_string(side) + " cells a side (limit " +
      std::to_string(std::floor(std::sqrt(kMaxGridCells))) + ")");
  }
  const double coarse_headings =
    2.0 * (cfg.coarse_search_angle_offset + (cfg.use_response_expansion ? kExpansionPasses * kExpansionStep : 0.0)) /
      cfg.coarse_angle_resolution +
    1.0;
  const double coarse_positions = 0.5 * whole + 1.0;  // per axis: every second cell of the window
  if (!std::isfinite(coarse_headings) || coarse_headings > kMaxHeadings || fine_steps + 1.0 > kMaxHeadings) {
    fail(
      "too many search headings: coarse_search_angle_offset " + std::to_string(cfg.coarse_search_angle_offset) +
      ", coarse_angle_resolution " + std::to_string(cfg.coarse_angle_resolution) + ", fine_search_angle_offset " +
      std::to_string(cfg.fine_search_angle_offset) + " (limit " + std::to_string(static_cast<int>(kMaxHeadings)) +
      " per pass)");
  }
  if (coarse_positions * coarse_positions * coarse_headings > kMaxPassPoses) {
    fail(
      "search too large: " + std::to_string(coarse_positions * coarse_positions * coarse_headings) +
      " poses in the coarse pass (window " + std::to_string(cfg.search_space_dimension) + " m at resolution " +
      std::to_string(res) + " m, " + std::to_string(coarse_headings) + " headings)");
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// View-point culling

Points2 findValidPoints(const Points2 & points, const Eigen::Vector2d & view_point)
{
  Points2 kept;
  kept.reserve(points.size());
  Eigen::Vector2d ref(0.0, 0.0);
  bool ref_set = false;
  std::size_t first_pending = 0;
  const double vx = view_point.x();
  const double vy = view_point.y();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector2d & p = points[i];
    if (!ref_set && !std::isnan(p.x()) && !std::isnan(p.y())) {
      ref = p;
      ref_set = true;
    }
    const double dx = ref.x() - p.x();
    const double dy = ref.y() - p.y();
    if (!(dx * dx + dy * dy > kCheckpointSquaredDistance)) continue;  // stays pending (also NaN)
    // Side of p relative to the line from the view point through the previous checkpoint. Kept in this form: with
    // infinite coordinates the IEEE result depends on it.
    const double side = p.x() * (vy - ref.y()) + p.y() * (ref.x() - vx) + (ref.y() * vx - ref.x() * vy);
    ref = p;
    if (!(side < 0.0)) {
      for (std::size_t k = first_pending; k < i; ++k) kept.push_back(points[k]);
    }
    first_pending = i;
  }
  return kept;
}

// ---------------------------------------------------------------------------------------------------------------------
// Matcher

/// One search pass: its inputs and results.
struct ScanMatcher2D::Pass
{
  gtsam::Pose2 centre;
  double extent = 0.0;  ///< position half-extent (m), the same along x and y
  double step = 0.0;  ///< position step (m)
  double angle_extent = 0.0;
  double angle_step = 0.0;
  bool penalize = true;
  bool coarse = true;
  const gtsam::Pose2 * penalty_centre = nullptr;

  gtsam::Pose2 pose;
  double best = -1.0;  ///< best score, before clamping to 1
  double response = 0.0;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< coarse pass only
  double heading_variance = 0.0;  ///< fine pass only
};

ScanMatcher2D::ScanMatcher2D(const MatcherConfig & cfg)
: cfg_(cfg)
{
  validateMatcherConfig(cfg_, "scan");
  const double res = cfg_.search_space_resolution;
  kappa_ = 1.0 / res;
  cell_ = 1.0 / kappa_;
  geo_.window = static_cast<int>(roundHalfAway(cfg_.search_space_dimension / res)) + 1;
  // The 1e-9 keeps a quotient like 20 / 0.05 = 400.00000000000006 from adding a cell.
  geo_.margin = static_cast<int>(std::ceil(cfg_.range_threshold / res - 1e-9));
  geo_.active = geo_.window + 2 * geo_.margin;
  geo_.kernel_half_width = static_cast<int>(roundHalfAway(2.0 * cfg_.smear_deviation / res));
  geo_.border = geo_.kernel_half_width + 1;
  geo_.side = geo_.active + 2 * geo_.border;

  const int h = geo_.kernel_half_width;
  const int w = 2 * h + 1;
  kernel_.resize(static_cast<std::size_t>(w * w));
  for (int dj = -h; dj <= h; ++dj) {
    for (int di = -h; di <= h; ++di) {
      const double dx = di * cell_;
      const double dy = dj * cell_;
      const double d = std::sqrt(dx * dx + dy * dy) / cfg_.smear_deviation;
      kernel_[static_cast<std::size_t>((dj + h) * w + (di + h))] =
        static_cast<std::uint8_t>(roundHalfAway(100.0 * std::exp(-0.5 * d * d)));
    }
  }
  const std::size_t cells = static_cast<std::size_t>(geo_.side) * static_cast<std::size_t>(geo_.side);
  grid_.assign(cells, 0);
  if (cfg_.max_pool_grid) pooled_.assign(cells, 0);
}

int ScanMatcher2D::kernelValue(int di, int dj) const
{
  const int h = geo_.kernel_half_width;
  if (std::abs(di) > h || std::abs(dj) > h) return 0;
  return kernel_[static_cast<std::size_t>((dj + h) * (2 * h + 1) + (di + h))];
}

bool ScanMatcher2D::cellOf(double v, double low, std::int64_t & cell) const
{
  const double f = roundHalfAway((v - low) * kappa_);
  if (!std::isfinite(f) || std::abs(f) > kMaxCell) return false;
  cell = static_cast<std::int64_t>(f);
  return true;
}

void ScanMatcher2D::clearDirty()
{
  const auto side = static_cast<std::size_t>(geo_.side);
  for (int y = dirty_lo_y_; y <= dirty_hi_y_; ++y) {
    std::fill(
      grid_.begin() + static_cast<std::ptrdiff_t>(y * side + dirty_lo_x_),
      grid_.begin() + static_cast<std::ptrdiff_t>(y * side + dirty_hi_x_ + 1),
      std::uint8_t{0});
    if (!pooled_.empty()) {
      std::fill(
        pooled_.begin() + static_cast<std::ptrdiff_t>(y * side + dirty_lo_x_),
        pooled_.begin() + static_cast<std::ptrdiff_t>(y * side + dirty_hi_x_ + 1),
        std::uint8_t{0});
    }
  }
  dirty_lo_x_ = dirty_lo_y_ = geo_.side;
  dirty_hi_x_ = dirty_hi_y_ = -1;
}

void ScanMatcher2D::drawPoint(const Eigen::Vector2d & p)
{
  if (!finite(p)) return;  // never drawn (the original converts it to an undefined cell)
  std::int64_t i = 0;
  std::int64_t j = 0;
  if (!cellOf(p.x(), x_low_, i) || !cellOf(p.y(), y_low_, j)) return;
  if (i < 0 || i >= geo_.active || j < 0 || j >= geo_.active) return;
  const int b = geo_.border;
  const int side = geo_.side;
  const int col = static_cast<int>(i) + b;
  const int row = static_cast<int>(j) + b;
  // A cell at 100 is skipped even when the 100 came from a neighbour's blur: the drawn grid then depends on the
  // order of the points, as in the original.
  if (grid_[static_cast<std::size_t>(row) * side + col] == kHit) return;
  const int h = geo_.kernel_half_width;
  const int w = 2 * h + 1;
  for (int dj = -h; dj <= h; ++dj) {
    std::uint8_t * out = &grid_[static_cast<std::size_t>(row + dj) * side + (col - h)];
    const std::uint8_t * k = &kernel_[static_cast<std::size_t>((dj + h) * w)];
    for (int di = 0; di < w; ++di) out[di] = std::max(out[di], k[di]);
  }
  dirty_lo_x_ = std::min(dirty_lo_x_, col - h);
  dirty_hi_x_ = std::max(dirty_hi_x_, col + h);
  dirty_lo_y_ = std::min(dirty_lo_y_, row - h);
  dirty_hi_y_ = std::max(dirty_hi_y_, row + h);
}

void ScanMatcher2D::buildPooledGrid()
{
  if (dirty_lo_x_ > dirty_hi_x_) return;
  // Radius: half a coarse position step (2 cells), so that the coarse lattice sees every cell.
  const int r = 1;
  const int side = geo_.side;
  const int x0 = std::max(0, dirty_lo_x_ - r);
  const int x1 = std::min(side - 1, dirty_hi_x_ + r);
  const int y0 = std::max(0, dirty_lo_y_ - r);
  const int y1 = std::min(side - 1, dirty_hi_y_ + r);
  const int w = x1 - x0 + 1;
  std::vector<std::uint8_t> row_max(static_cast<std::size_t>(w) * (y1 - y0 + 1), 0);
  for (int y = y0; y <= y1; ++y) {
    const std::uint8_t * in = &grid_[static_cast<std::size_t>(y) * side];
    std::uint8_t * out = &row_max[static_cast<std::size_t>(y - y0) * w];
    for (int x = x0; x <= x1; ++x) {
      std::uint8_t m = 0;
      for (int k = std::max(0, x - r); k <= std::min(side - 1, x + r); ++k) m = std::max(m, in[k]);
      out[x - x0] = m;
    }
  }
  for (int y = y0; y <= y1; ++y) {
    std::uint8_t * out = &pooled_[static_cast<std::size_t>(y) * side];
    for (int x = x0; x <= x1; ++x) {
      std::uint8_t m = 0;
      for (int k = std::max(y0, y - r); k <= std::min(y1, y + r); ++k) {
        m = std::max(m, row_max[static_cast<std::size_t>(k - y0) * w + (x - x0)]);
      }
      out[x] = m;
    }
  }
  // clearDirty() clears the pooled grid over the same box, so widen the box by the radius.
  dirty_lo_x_ = x0;
  dirty_hi_x_ = x1;
  dirty_lo_y_ = y0;
  dirty_hi_y_ = y1;
}

void ScanMatcher2D::placeAndDraw(const gtsam::Pose2 & centre, const std::vector<BaseScan> & base)
{
  clearDirty();
  const double half = 0.5 * static_cast<double>(geo_.active - 1) * cell_;
  x_low_ = centre.x() - half;
  y_low_ = centre.y() - half;
  const Eigen::Vector2d view(centre.x(), centre.y());
  Points2 world;
  for (const BaseScan & b : base) {
    if (b.points == nullptr) continue;
    world.clear();
    world.reserve(b.points->size());
    const double c = std::cos(b.pose.theta());
    const double s = std::sin(b.pose.theta());
    for (const Eigen::Vector2d & q : *b.points) {
      world.emplace_back(b.pose.x() + c * q.x() - s * q.y(), b.pose.y() + s * q.x() + c * q.y());
    }
    for (const Eigen::Vector2d & p : findValidPoints(world, view)) drawPoint(p);
  }
  if (cfg_.max_pool_grid) {
    buildPooledGrid();
    scored_ = &pooled_;
  } else {
    scored_ = &grid_;
  }
}

void ScanMatcher2D::runPass(const Points2 & scan, Pass & p) const
{
  const std::vector<std::uint8_t> & grid = *scored_;
  const int side = geo_.side;
  const int b = geo_.border;
  const int n_pos = searchSteps(p.extent, p.step);
  const int n_head = searchSteps(p.angle_extent, p.angle_step);
  const std::size_t n_beams = scan.size();
  const double divisor = static_cast<double>(n_beams) * 100.0;

  std::vector<double> heading(static_cast<std::size_t>(n_head));
  for (int k = 0; k < n_head; ++k) heading[k] = (p.centre.theta() - p.angle_extent) + k * p.angle_step;
  std::vector<double> offset(static_cast<std::size_t>(n_pos));
  for (int i = 0; i < n_pos; ++i) offset[i] = -p.extent + i * p.step;

  // Cell offset of every beam per heading, and their extremes for a bounds-check-free fast path.
  struct Span
  {
    int lo_i = 0, hi_i = 0, lo_j = 0, hi_j = 0;
  };

  std::vector<int> di(static_cast<std::size_t>(n_head) * n_beams, kOffGrid);
  std::vector<int> dj(di.size(), kOffGrid);
  std::vector<Span> span(static_cast<std::size_t>(n_head));
  for (int k = 0; k < n_head; ++k) {
    const double c = std::cos(heading[k]);
    const double s = std::sin(heading[k]);
    Span & sp = span[k];
    bool any = false;
    for (std::size_t m = 0; m < n_beams; ++m) {
      const Eigen::Vector2d & q = scan[m];
      if (!finite(q)) continue;  // counts in the divisor, never scores
      const double ux = c * q.x() - s * q.y();
      const double uy = s * q.x() + c * q.y();
      // Through absolute coordinates, as in the original: this can differ from round(ux * kappa) by one cell.
      const double fi = roundHalfAway(((ux + x_low_) - x_low_) * kappa_);
      const double fj = roundHalfAway(((uy + y_low_) - y_low_) * kappa_);
      if (!std::isfinite(fi) || !std::isfinite(fj) || std::abs(fi) > kMaxCell || std::abs(fj) > kMaxCell) continue;
      const int oi = static_cast<int>(fi);
      const int oj = static_cast<int>(fj);
      di[k * n_beams + m] = oi;
      dj[k * n_beams + m] = oj;
      if (!any) {
        sp = Span{oi, oi, oj, oj};
        any = true;
      } else {
        sp.lo_i = std::min(sp.lo_i, oi);
        sp.hi_i = std::max(sp.hi_i, oi);
        sp.lo_j = std::min(sp.lo_j, oj);
        sp.hi_j = std::max(sp.hi_j, oj);
      }
    }
  }

  // Sum of the grid values under the beams of heading k with the scan at stored cell (col, row).
  const auto sum_at = [&](std::int64_t col, std::int64_t row, int k) -> std::int64_t {
    const Span & sp = span[k];
    const int * oi = &di[k * n_beams];
    const int * oj = &dj[k * n_beams];
    std::int64_t sum = 0;
    if (col + sp.lo_i >= 0 && col + sp.hi_i < side && row + sp.lo_j >= 0 && row + sp.hi_j < side) {
      const std::uint8_t * base = &grid[static_cast<std::size_t>(row) * side + col];
      for (std::size_t m = 0; m < n_beams; ++m) {
        if (oi[m] == kOffGrid) continue;
        sum += base[static_cast<std::ptrdiff_t>(oj[m]) * side + oi[m]];
      }
      return sum;
    }
    // Near the edge: a beam outside the stored grid adds 0 (checked per axis, never through a neighbouring row).
    for (std::size_t m = 0; m < n_beams; ++m) {
      if (oi[m] == kOffGrid) continue;
      const std::int64_t x = col + oi[m];
      const std::int64_t y = row + oj[m];
      if (x < 0 || x >= side || y < 0 || y >= side) continue;
      sum += grid[static_cast<std::size_t>(y) * side + static_cast<std::size_t>(x)];
    }
    return sum;
  };
  const auto response_at = [&](double x, double y, int k) -> double {
    std::int64_t ci = 0;
    std::int64_t cj = 0;
    if (n_beams == 0 || !cellOf(x, x_low_, ci) || !cellOf(y, y_low_, cj)) return 0.0;
    return static_cast<double>(sum_at(ci + b, cj + b, k)) / divisor;
  };

  // Penalty reference: the pass centre, or the given penalty centre.
  const gtsam::Pose2 * pc = p.penalty_centre;
  const double heading_shift = pc ? wrapAngle(p.centre.theta() - pc->theta()) : 0.0;

  const std::size_t n_cand = static_cast<std::size_t>(n_pos) * n_pos * n_head;
  std::vector<double> score(n_cand, 0.0);
#pragma omp parallel for schedule(static)
  for (int j = 0; j < n_pos; ++j) {
    const double y = p.centre.y() + offset[j];
    for (int i = 0; i < n_pos; ++i) {
      const double x = p.centre.x() + offset[i];
      for (int k = 0; k < n_head; ++k) {
        double s = response_at(x, y, k);
        if (p.penalize && s > kTolerance) {
          const double dx = pc ? x - pc->x() : offset[i];
          const double dy = pc ? y - pc->y() : offset[j];
          const double da = (heading[k] - p.centre.theta()) + heading_shift;
          s *= distancePenalty(dx * dx + dy * dy, cfg_) * anglePenalty(da, cfg_);
        }
        score[(static_cast<std::size_t>(j) * n_pos + i) * n_head + k] = s;
      }
    }
  }

  // Best score, then the average of every candidate within the tolerance of it (fixed order: y, x, heading).
  double best = -1.0;
  for (const double s : score) {
    if (s > best) best = s;
  }
  double sum_x = 0.0, sum_y = 0.0, sum_sin = 0.0, sum_cos = 0.0;
  std::size_t ties = 0;
  std::vector<double> position_best(static_cast<std::size_t>(n_pos) * n_pos, 0.0);
  for (int j = 0; j < n_pos; ++j) {
    for (int i = 0; i < n_pos; ++i) {
      for (int k = 0; k < n_head; ++k) {
        const double s = score[(static_cast<std::size_t>(j) * n_pos + i) * n_head + k];
        double & pb = position_best[static_cast<std::size_t>(j) * n_pos + i];
        if (s > pb) pb = s;
        if (std::abs(s - best) > kTolerance) continue;
        const double a = wrapAngle(heading[k]);
        sum_x += p.centre.x() + offset[i];
        sum_y += p.centre.y() + offset[j];
        sum_sin += std::sin(a);
        sum_cos += std::cos(a);
        ++ties;
      }
    }
  }
  const double count = static_cast<double>(ties);  // >= 1: the best candidate itself
  p.pose = gtsam::Pose2(sum_x / count, sum_y / count, std::atan2(sum_sin / count, sum_cos / count));
  p.best = best;
  p.response = std::min(best, 1.0);

  if (p.coarse) {
    // Positional covariance from the spread of the near-best positions (best over all headings per position).
    Eigen::Matrix3d & cov = p.covariance;
    cov.setIdentity();
    if (best < kTolerance) {
      cov(0, 0) = kMaximumVariance;
      cov(1, 1) = kMaximumVariance;
      cov(2, 2) = 4.0 * p.angle_step * p.angle_step;
      return;
    }
    const double dx = p.pose.x() - p.centre.x();
    const double dy = p.pose.y() - p.centre.y();
    double w = 0.0, sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (int j = 0; j < n_pos; ++j) {
      for (int i = 0; i < n_pos; ++i) {
        const double g = position_best[static_cast<std::size_t>(j) * n_pos + i];
        if (!(g >= best - kCovarianceResponseBand)) continue;
        const double ex = offset[i] - dx;
        const double ey = offset[j] - dy;
        w += g;
        sxx += ex * ex * g;
        sxy += ex * ey * g;
        syy += ey * ey * g;
      }
    }
    if (w > kTolerance) {
      // The floor applies before the division by best and not to the xy term, as in the original.
      const double vxx = std::max(sxx / w, 0.1 * p.step * p.step);
      const double vyy = std::max(syy / w, 0.1 * p.step * p.step);
      const double vxy = sxy / w;
      cov(0, 0) = vxx / best;
      cov(1, 1) = vyy / best;
      cov(0, 1) = cov(1, 0) = vxy / best;
      cov(2, 2) = 4.0 * p.angle_step * p.angle_step;
    }
    if (std::abs(cov(0, 0)) <= kTolerance) cov(0, 0) = kMaximumVariance;
    if (std::abs(cov(1, 1)) <= kTolerance) cov(1, 1) = kMaximumVariance;
    return;
  }

  // Heading variance (fine pass): unpenalised responses at the best cell over the fine headings.
  const double best_heading = nextTo(p.pose.theta(), p.centre.theta());
  double w = 0.0, s_theta = 0.0;
  for (int k = 0; k < n_head; ++k) {
    const double r = response_at(p.pose.x(), p.pose.y(), k);
    if (!(r >= best - kCovarianceResponseBand)) continue;
    const double d = heading[k] - best_heading;
    w += r;
    s_theta += d * d * r;
  }
  const double step2 = p.angle_step * p.angle_step;
  if (w > kTolerance) {
    if (s_theta < kTolerance) s_theta = step2;
    p.heading_variance = s_theta / w;
  } else {
    p.heading_variance = 1000.0 * step2;
  }
}

MatchResult ScanMatcher2D::match(
  const Points2 & scan,
  const gtsam::Pose2 & guess,
  const std::vector<BaseScan> & base,
  bool penalize,
  bool refine,
  const gtsam::Pose2 * penalty_centre)
{
  MatchResult result;
  if (scan.empty()) {
    result.sensor_pose = guess;
    result.covariance = Eigen::Matrix3d::Zero();
    result.covariance(0, 0) = kMaximumVariance;
    result.covariance(1, 1) = kMaximumVariance;
    result.covariance(2, 2) = 4.0 * cfg_.coarse_angle_resolution * cfg_.coarse_angle_resolution;
    result.response = 0.0;
    return result;
  }

  placeAndDraw(guess, base);

  Pass coarse;
  coarse.centre = guess;
  coarse.extent = 0.5 * static_cast<double>(geo_.window - 1) * cell_;
  coarse.step = 2.0 * cell_;
  coarse.angle_extent = cfg_.coarse_search_angle_offset;
  coarse.angle_step = cfg_.coarse_angle_resolution;
  coarse.penalize = penalize;
  coarse.coarse = true;
  coarse.penalty_centre = penalty_centre;
  runPass(scan, coarse);
  // Nothing matched: widen the heading search, 20 deg more each time.
  if (cfg_.use_response_expansion && std::abs(coarse.response) <= kTolerance) {
    for (int m = 1; m <= kExpansionPasses; ++m) {
      coarse.angle_extent += kExpansionStep;
      runPass(scan, coarse);
      if (std::abs(coarse.response) > kTolerance) break;
    }
  }

  result.covariance = coarse.covariance;
  // On the outer ring of the coarse lattice (half a cell of slack for the tie average).
  const double ring = coarse.extent - 0.5 * cell_;
  result.border_x = std::abs(coarse.pose.x() - guess.x()) > ring;
  result.border_y = std::abs(coarse.pose.y() - guess.y()) > ring;

  if (refine) {
    Pass fine;
    fine.centre = coarse.pose;
    fine.extent = cell_;
    fine.step = cell_;
    fine.angle_extent = 0.5 * cfg_.coarse_angle_resolution;
    fine.angle_step = cfg_.fine_search_angle_offset;
    fine.penalize = penalize;
    fine.coarse = false;
    fine.penalty_centre = penalty_centre;
    runPass(scan, fine);
    result.sensor_pose = fine.pose;
    result.response = fine.response;
    if (cfg_.max_pool_grid) {
      // Spec addendum 1. The coarse headings can sit half a step off the true heading; far points then miss and
      // the spread of the scores over position is wrong. Take the position covariance from one more coarse pass
      // over the same window, with its headings centred on the refined heading.
      Pass spread = coarse;
      spread.centre = gtsam::Pose2(guess.x(), guess.y(), fine.pose.theta());
      runPass(scan, spread);
      result.covariance.topLeftCorner<2, 2>() = spread.covariance.topLeftCorner<2, 2>();
    }
    result.covariance(2, 2) = fine.heading_variance;
  } else {
    result.sensor_pose = coarse.pose;
    result.response = coarse.response;
  }
  result.covariance(0, 2) = result.covariance(2, 0) = 0.0;
  result.covariance(1, 2) = result.covariance(2, 1) = 0.0;
  return result;
}

}  // namespace eidos::scan2d
