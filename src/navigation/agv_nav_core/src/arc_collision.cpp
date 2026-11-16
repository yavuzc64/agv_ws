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

#include "agv_nav_core/arc_collision.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "agv_nav_core/geometry.hpp"

namespace agv_nav_core
{

namespace
{

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kParallelTolerance_m = 1e-12;
constexpr double kMinRadius_m = 1e-9;

/** Duz harekette noktanin govde cokgenine degmesine kadar gecen sureyi dondurur [s]. */
double computeStraightTime(const Point2D & point, double linear_mps, const Polygon & footprint)
{
  // Robot ileri giderken nokta robot cercevesinde -x yonunde |v| hiziyla kayar (geri giderken
  // +x). Bu isinin kenarlarla ilk kesisimine uzaklik d ise sure d / |v| olur.
  const double direction = linear_mps > 0.0 ? -1.0 : 1.0;
  double best_travel_m = kInfinity;
  for (std::size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const Point2D & a = footprint[j];
    const Point2D & b = footprint[i];
    const double edge_dy_m = b.y_m - a.y_m;
    if (std::abs(edge_dy_m) < kParallelTolerance_m) {
      continue;
    }
    const double edge_fraction = (point.y_m - a.y_m) / edge_dy_m;
    if (edge_fraction < 0.0 || edge_fraction > 1.0) {
      continue;
    }
    const double hit_x_m = a.x_m + edge_fraction * (b.x_m - a.x_m);
    const double travel_m = (hit_x_m - point.x_m) * direction;
    if (travel_m >= 0.0) {
      best_travel_m = std::min(best_travel_m, travel_m);
    }
  }
  return best_travel_m / std::abs(linear_mps);
}

/** Yay ya da pivot hareketinde noktanin govde cokgenine degmesine kadar gecen sure [s]. */
double computeArcTime(const Point2D & point, const Twist2D & twist, const Polygon & footprint)
{
  // Robot cercevesinde sabit nokta p' = (-v + w p_y, -w p_x) ile hareket eder: anlik donme
  // merkezi c = (0, v / w) etrafinda -w acisal hiziyla doner (tasarim 5.3). Pivotta c = 0.
  const Point2D center{0.0, twist.linear_mps / twist.angular_rad_s};
  const double radius_m = distanceBetween(center, point);
  if (radius_m < kMinRadius_m) {
    return kInfinity;
  }
  const double start_angle_rad = std::atan2(point.y_m - center.y_m, point.x_m - center.x_m);
  const double turn_sign = twist.angular_rad_s > 0.0 ? 1.0 : -1.0;
  double best_angle_rad = kInfinity;
  for (std::size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const Intersections hits =
      intersectCircleWithSegment(center, radius_m, footprint[j], footprint[i]);
    for (int k = 0; k < hits.count; ++k) {
      const double hit_angle_rad =
        std::atan2(hits.points[k].y_m - center.y_m, hits.points[k].x_m - center.x_m);
      // Noktanin kesisime kadar kat edecegi aci: aci phi(t) = phi_0 - w t oldugundan
      // delta = mod(sign(w) (phi_0 - phi_q), 2 pi).
      double swept_rad = std::fmod(turn_sign * (start_angle_rad - hit_angle_rad), 2.0 * M_PI);
      if (swept_rad < 0.0) {
        swept_rad += 2.0 * M_PI;
      }
      best_angle_rad = std::min(best_angle_rad, swept_rad);
    }
  }
  return best_angle_rad / std::abs(twist.angular_rad_s);
}

}  // namespace

/**
 * base_link'te sabit duran bir noktanin, verilen hizla giden robotun govde cokgenine
 * degmesine kadar gecen sureyi kapali formda dondurur [s]. Nokta iceride ise 0, ufuk icinde
 * carpisma yoksa sonsuz doner; adim adim simulasyon yoktur.
 */
double computeTimeToCollision(
  const Point2D & point, const Twist2D & twist, const Polygon & footprint,
  const ArcParams & params)
{
  if (footprint.size() < 3) {
    return kInfinity;
  }
  if (isPointInPolygon(point, footprint)) {
    return 0.0;
  }
  const double linear_mps = std::abs(twist.linear_mps);
  const double angular_rad_s = std::abs(twist.angular_rad_s);
  const bool is_straight = angular_rad_s<params.angular_epsilon_rad_s ||
      linear_mps / angular_rad_s> params.max_radius_m;
  double time_s = kInfinity;
  if (!is_straight) {
    time_s = computeArcTime(point, twist, footprint);
  } else if (linear_mps >= params.linear_epsilon_mps) {
    time_s = computeStraightTime(point, twist.linear_mps, footprint);
  }
  return time_s > params.horizon_s ? kInfinity : time_s;
}

/**
 * Nokta kumesinin carpisma surelerinden k. en kucugunu (k = min_points) dondurur; boylece
 * tek bir hatali lidar noktasi robotu durdurmaz (tasarim 5.3).
 */
CriticalTime findCriticalTime(
  const std::vector<Point2D> & points, const Twist2D & twist, const Polygon & footprint,
  const ArcParams & params, std::size_t min_points)
{
  std::vector<std::pair<double, std::size_t>> finite_times;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double time_s = computeTimeToCollision(points[i], twist, footprint, params);
    if (std::isfinite(time_s)) {
      finite_times.emplace_back(time_s, i);
    }
  }
  const std::size_t rank = std::max<std::size_t>(min_points, 1);
  if (finite_times.size() < rank) {
    return {kInfinity, 0, false};
  }
  std::nth_element(finite_times.begin(), finite_times.begin() + (rank - 1), finite_times.end());
  return {finite_times[rank - 1].first, finite_times[rank - 1].second, true};
}

}  // namespace agv_nav_core
