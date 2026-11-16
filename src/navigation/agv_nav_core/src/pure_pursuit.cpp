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

#include "agv_nav_core/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "agv_nav_core/geometry.hpp"

namespace agv_nav_core
{

namespace
{
constexpr double kMinDistanceSquared_m2 = 1e-9;
}  // namespace

/** Hiza bagli lookahead mesafesini verilen araliga kirparak dondurur [m]. */
double computeLookaheadDistance(
  double speed_mps, double lookahead_time_s, double min_distance_m, double max_distance_m)
{
  return std::clamp(lookahead_time_s * std::abs(speed_mps), min_distance_m, max_distance_m);
}

/**
 * Robot merkezli lookahead cemberinin yolla kesisimini robot cercevesinde dondurur.
 * Yolun sonu cemberin icindeyse son nokta, yol cemberin disinda basliyorsa ilk nokta doner.
 */
Point2D findLookaheadPoint(const std::vector<PathSample> & horizon, double lookahead_m)
{
  if (horizon.empty()) {
    return {};
  }
  const Point2D origin{};
  for (std::size_t i = 1; i < horizon.size(); ++i) {
    const Point2D & inner = horizon[i - 1].position;
    const Point2D & outer = horizon[i].position;
    if (distanceBetween(origin, inner) < lookahead_m &&
      distanceBetween(origin, outer) >= lookahead_m)
    {
      // Iki yol noktasi arasinda enterpolasyon: nokta atlamaya gore daha puruzsuz direksiyon.
      const Intersections hits = intersectCircleWithSegment(origin, lookahead_m, inner, outer);
      return hits.count > 0 ? hits.points[hits.count - 1] : outer;
    }
  }
  const bool starts_outside = distanceBetween(origin, horizon.front().position) >= lookahead_m;
  return starts_outside ? horizon.front().position : horizon.back().position;
}

/** Robotu lookahead noktasina tasiyan yayin egriligini dondurur [1/m]. */
double computeCurvature(const Point2D & lookahead_point)
{
  // Pure pursuit: kappa = 2 y / d^2. Paydada sabit L^2 yerine gercek uzakligin karesi
  // kullanilir; yol sonunda lookahead kisaldiginda formul dogru kalir (tasarim 4.3).
  const double distance_squared_m2 =
    lookahead_point.x_m * lookahead_point.x_m + lookahead_point.y_m * lookahead_point.y_m;
  if (distance_squared_m2 < kMinDistanceSquared_m2) {
    return 0.0;
  }
  return 2.0 * lookahead_point.y_m / distance_squared_m2;
}

/** Surus yonu ile lookahead noktasi arasindaki aciyi dondurur; geri suruste arka eksene gore. */
double computeHeadingError(const Point2D & lookahead_point, bool is_reversing)
{
  const double bearing_rad = std::atan2(lookahead_point.y_m, lookahead_point.x_m);
  return is_reversing ? normalizeAngle(bearing_rad - M_PI) : bearing_rad;
}

}  // namespace agv_nav_core
