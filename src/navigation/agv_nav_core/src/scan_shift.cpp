// Copyright 2026 agv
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

#include "agv_nav_core/scan_shift.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace agv_nav_core
{

namespace
{

constexpr int kBins = 720;                    /**< 0.5 derecelik aci kutulari. */
constexpr double kResidualClip_m = 0.3;       /**< Tek noktanin hataya en buyuk katkisi [m]. */
constexpr double kKeptFraction = 0.9;         /**< En buyuk artiklar (gecen cisim) atilir. */
constexpr std::size_t kMaxPoints = 360;       /**< Hesap yuku siniri. */

/** Acinin (rad) kesirli kutu konumunu dondurur. */
double binPosition(double angle_rad)
{
  return (angle_rad + M_PI) / (2.0 * M_PI) * kBins;
}

}  // namespace

/** Noktalari lidar cevresinde aci kutularina dizer; kutuda en yakin menzil kalir. */
RangeProfile buildRangeProfile(
  const std::vector<Point2D> & points, const Point2D & lidar, const ScanShiftParams & params)
{
  RangeProfile profile;
  profile.ranges_m.assign(kBins, 0.0);
  for (const Point2D & point : points) {
    const double dx = point.x_m - lidar.x_m;
    const double dy = point.y_m - lidar.y_m;
    const double range_m = std::hypot(dx, dy);
    if (range_m < params.min_range_m || range_m > params.max_range_m) {
      continue;
    }
    const int bin = static_cast<int>(binPosition(std::atan2(dy, dx))) % kBins;
    if (profile.ranges_m[bin] <= 0.0 || range_m < profile.ranges_m[bin]) {
      profile.ranges_m[bin] = range_m;
    }
  }
  return profile;
}

/**
 * Robot referanstan beri shift kadar otelenip turn_rad donduyse simdiki noktalar referans
 * taramada nereye duser: p_ref = shift + R(psi) p. Noktanin referans menzilinden farkinin
 * kirpilmis ortalamasini dondurur; yeterli nokta eslesmezse deger yoktur.
 */
std::optional<double> computeShiftError(
  const std::vector<Point2D> & points, const Point2D & lidar, const RangeProfile & reference,
  const ScanShift & shift, double turn_rad, const ScanShiftParams & params)
{
  if (reference.ranges_m.size() != static_cast<std::size_t>(kBins)) {
    return std::nullopt;
  }
  const double c = std::cos(turn_rad);
  const double s = std::sin(turn_rad);
  const std::size_t stride = points.size() / kMaxPoints + 1;
  std::vector<double> residuals;
  residuals.reserve(kMaxPoints);
  for (std::size_t i = 0; i < points.size(); i += stride) {
    const double own_range_m = std::hypot(points[i].x_m - lidar.x_m, points[i].y_m - lidar.y_m);
    if (own_range_m < params.min_range_m || own_range_m > params.max_range_m) {
      continue;
    }
    const double dx = shift.x_m + c * points[i].x_m - s * points[i].y_m - lidar.x_m;
    const double dy = shift.y_m + s * points[i].x_m + c * points[i].y_m - lidar.y_m;
    const double position = binPosition(std::atan2(dy, dx)) - 0.5;
    const int low = (static_cast<int>(std::floor(position)) + kBins) % kBins;
    const double first_m = reference.ranges_m[low];
    const double second_m = reference.ranges_m[(low + 1) % kBins];
    if (first_m <= 0.0 && second_m <= 0.0) {
      continue;
    }
    double expected_m = first_m > 0.0 ? first_m : second_m;
    // Iki komsu kutu ayni yuzeydeyse aradaki aci icin dogrusal ara deger alinir.
    if (first_m > 0.0 && second_m > 0.0 && std::abs(first_m - second_m) < kResidualClip_m) {
      const double fraction = position - std::floor(position);
      expected_m = first_m + fraction * (second_m - first_m);
    }
    residuals.push_back(std::min(std::abs(std::hypot(dx, dy) - expected_m), kResidualClip_m));
  }
  if (static_cast<int>(residuals.size()) < std::max(params.min_points, 2)) {
    return std::nullopt;
  }
  const std::size_t kept = static_cast<std::size_t>(residuals.size() * kKeptFraction);
  std::nth_element(residuals.begin(), residuals.begin() + kept - 1, residuals.end());
  double sum_m = 0.0;
  for (std::size_t i = 0; i < kept; ++i) {
    sum_m += residuals[i];
  }
  return sum_m / kept;
}

/**
 * Otelemeyi izgara uzerinde arar. En iyi hata buyukse ya da ileri yonde probe kadar kaydirmak
 * hatayi min_contrast kadar artirmiyorsa (duz koridor) sonuc gecersizdir.
 */
std::optional<ScanShift> estimateScanShift(
  const std::vector<Point2D> & points, const Point2D & lidar, const RangeProfile & reference,
  double turn_rad, const ScanShiftSearch & search, const ScanShiftParams & params)
{
  if (search.step_m <= 0.0) {
    return std::nullopt;
  }
  const int count_x = static_cast<int>(std::lround(search.range_x_m / search.step_m));
  const int count_y = static_cast<int>(std::lround(search.range_y_m / search.step_m));
  ScanShift best;
  double best_error_m = std::numeric_limits<double>::infinity();
  for (int i = -count_x; i <= count_x; ++i) {
    for (int j = -count_y; j <= count_y; ++j) {
      const ScanShift shift{i * search.step_m, j * search.step_m};
      const auto error_m = computeShiftError(points, lidar, reference, shift, turn_rad, params);
      if (error_m && *error_m < best_error_m) {
        best_error_m = *error_m;
        best = shift;
      }
    }
  }
  if (best_error_m > params.max_error_m) {
    return std::nullopt;
  }
  for (const double offset_m : {-search.probe_m, search.probe_m}) {
    const ScanShift probe{best.x_m + offset_m, best.y_m};
    const auto error_m = computeShiftError(points, lidar, reference, probe, turn_rad, params);
    if (error_m && *error_m - best_error_m < params.min_contrast_m) {
      return std::nullopt;
    }
  }
  return best;
}

}  // namespace agv_nav_core
