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

#include "agv_collision_monitor/scan_conversion.hpp"

#include <cmath>
#include <cstddef>

namespace agv_collision_monitor
{

/**
 * Tarama menzillerini base_link cercevesinde noktalara cevirir; sonlu olmayan ve menzil
 * araliginin disindaki isinlar atilir.
 */
std::vector<agv_nav_core::Point2D> convertScanToPoints(
  const std::vector<float> & ranges_m, const ScanGeometry & geometry,
  const PlanarTransform & transform)
{
  std::vector<agv_nav_core::Point2D> points;
  points.reserve(ranges_m.size());
  for (std::size_t i = 0; i < ranges_m.size(); ++i) {
    const double range_m = ranges_m[i];
    if (!std::isfinite(range_m) || range_m < geometry.range_min_m ||
      range_m > geometry.range_max_m)
    {
      continue;
    }
    // Isin lidar duzleminde (r cos, r sin) noktasidir; donme matrisinin 2x2 blogu ve
    // oteleme ile base_link xy duzlemine izdusurulur.
    const double angle_rad = geometry.angle_min_rad + i * geometry.angle_increment_rad;
    const double laser_x_m = range_m * std::cos(angle_rad);
    const double laser_y_m = range_m * std::sin(angle_rad);
    points.push_back(
      {transform.xx * laser_x_m + transform.xy * laser_y_m + transform.x_m,
        transform.yx * laser_x_m + transform.yy * laser_y_m + transform.y_m});
  }
  return points;
}

}  // namespace agv_collision_monitor
