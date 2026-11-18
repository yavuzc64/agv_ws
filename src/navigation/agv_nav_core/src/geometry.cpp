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

#include "agv_nav_core/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace agv_nav_core
{

namespace
{
constexpr double kBoundaryTolerance_m = 1e-9;
constexpr double kDegenerateLengthSquared_m2 = 1e-18;
}  // namespace

/** Aciyi (-pi, pi] araligina sarar. */
double normalizeAngle(double angle_rad)
{
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

/** Iki nokta arasindaki uzakligi dondurur [m]. */
double distanceBetween(const Point2D & first, const Point2D & second)
{
  return std::hypot(second.x_m - first.x_m, second.y_m - first.y_m);
}

/** Noktayi, verilen pozun tanimladigi yerel cerceveye cevirir. */
Point2D transformToLocal(const Pose2D & frame, const Point2D & point)
{
  // Once oteleme cikarilir, sonra cerceve yonunun tersi kadar dondurulur.
  const double dx_m = point.x_m - frame.x_m;
  const double dy_m = point.y_m - frame.y_m;
  const double cos_yaw = std::cos(frame.yaw_rad);
  const double sin_yaw = std::sin(frame.yaw_rad);
  return {cos_yaw * dx_m + sin_yaw * dy_m, -sin_yaw * dx_m + cos_yaw * dy_m};
}

/** Noktanin dogru parcasina en kisa uzakligini dondurur [m]. */
double distanceToSegment(const Point2D & point, const Point2D & start, const Point2D & end)
{
  const double dx_m = end.x_m - start.x_m;
  const double dy_m = end.y_m - start.y_m;
  const double length_squared_m2 = dx_m * dx_m + dy_m * dy_m;
  if (length_squared_m2 < kDegenerateLengthSquared_m2) {
    return distanceBetween(point, start);
  }
  // Noktanin parca uzerindeki izdusum parametresi [0, 1] araligina kirpilir.
  const double projection =
    ((point.x_m - start.x_m) * dx_m + (point.y_m - start.y_m) * dy_m) / length_squared_m2;
  const double clamped = std::clamp(projection, 0.0, 1.0);
  return distanceBetween(point, {start.x_m + clamped * dx_m, start.y_m + clamped * dy_m});
}

/** Nokta cokgenin icinde ya da kenarinda ise true dondurur. */
bool isPointInPolygon(const Point2D & point, const Polygon & polygon)
{
  const std::size_t count = polygon.size();
  if (count < 3) {
    return false;
  }
  bool is_inside = false;
  for (std::size_t i = 0, j = count - 1; i < count; j = i++) {
    const Point2D & a = polygon[i];
    const Point2D & b = polygon[j];
    if (distanceToSegment(point, a, b) < kBoundaryTolerance_m) {
      return true;
    }
    // Isin atma: noktadan +x yonune giden isin kenari tek sayida keserse nokta iceridedir.
    const bool crosses_ray = (a.y_m > point.y_m) != (b.y_m > point.y_m);
    if (crosses_ray &&
      point.x_m < (b.x_m - a.x_m) * (point.y_m - a.y_m) / (b.y_m - a.y_m) + a.x_m)
    {
      is_inside = !is_inside;
    }
  }
  return is_inside;
}

/** Cemberin dogru parcasiyla kesisim noktalarini dondurur (0, 1 ya da 2 nokta). */
Intersections intersectCircleWithSegment(
  const Point2D & center, double radius_m, const Point2D & start, const Point2D & end)
{
  Intersections result;
  // q(t) = start + t (end - start), |q(t) - center|^2 = r^2 ikinci derece denklemi:
  // a t^2 + b t + c = 0; yalniz t [0, 1] araligindaki kokler parca uzerindedir.
  const double dx_m = end.x_m - start.x_m;
  const double dy_m = end.y_m - start.y_m;
  const double fx_m = start.x_m - center.x_m;
  const double fy_m = start.y_m - center.y_m;
  const double a = dx_m * dx_m + dy_m * dy_m;
  if (a < kDegenerateLengthSquared_m2) {
    return result;
  }
  const double b = 2.0 * (fx_m * dx_m + fy_m * dy_m);
  const double c = fx_m * fx_m + fy_m * fy_m - radius_m * radius_m;
  const double discriminant = b * b - 4.0 * a * c;
  if (discriminant < 0.0) {
    return result;
  }
  const double root = std::sqrt(discriminant);
  const double candidates[2] = {(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)};
  const int candidate_count = root > 0.0 ? 2 : 1;
  for (int i = 0; i < candidate_count; ++i) {
    const double t = candidates[i];
    if (t >= 0.0 && t <= 1.0) {
      result.points[result.count++] = {start.x_m + t * dx_m, start.y_m + t * dy_m};
    }
  }
  return result;
}

/** Dikdortgeni saat yonunun tersine sirali dort koseli cokgene cevirir. */
Polygon makeBoxPolygon(const Box & box)
{
  return {
    {box.x_max_m, box.y_max_m}, {box.x_min_m, box.y_max_m},
    {box.x_min_m, box.y_min_m}, {box.x_max_m, box.y_min_m}};
}

/** Dikdortgeni onde, arkada ve yanlarda ayri paylarla buyutur. */
Box inflateBox(const Box & box, double front_m, double rear_m, double side_m)
{
  return {box.x_min_m - rear_m, box.x_max_m + front_m, box.y_min_m - side_m,
    box.y_max_m + side_m};
}

/**
 * base_link merkezli sekizgen govdeyi saat yonunun tersine sirali dondurur: on/arka duz kenar
 * front_edge, yan duz kenar side_edge uzunlugunda; koseler pahlidir. Kenarlar govde olcusune
 * esit ya da buyukse pah yoktur ve dikdortgen doner.
 */
Polygon makeOctagonPolygon(
  double length_m, double width_m, double front_edge_m, double side_edge_m)
{
  const double half_length_m = length_m / 2.0;
  const double half_width_m = width_m / 2.0;
  const double half_front_m = front_edge_m / 2.0;
  const double half_side_m = side_edge_m / 2.0;
  if (half_front_m >= half_width_m || half_side_m >= half_length_m) {
    return makeBoxPolygon({-half_length_m, half_length_m, -half_width_m, half_width_m});
  }
  return {
    {half_length_m, -half_front_m}, {half_length_m, half_front_m},
    {half_side_m, half_width_m}, {-half_side_m, half_width_m},
    {-half_length_m, half_front_m}, {-half_length_m, -half_front_m},
    {-half_side_m, -half_width_m}, {half_side_m, -half_width_m}};
}

/**
 * Disbukey ve saat yonunun tersine sirali cokgeni onde, arkada ve yanlarda ayri paylarla
 * buyutur. Dikdortgende sonuc inflateBox ile aynidir.
 */
Polygon inflatePolygon(const Polygon & polygon, double front_m, double rear_m, double side_m)
{
  const std::size_t count = polygon.size();
  if (count < 3) {
    return polygon;
  }
  // Her kenar disa dogru normali boyunca otelenir. Pay, normalin x bileseni icin on ya da arka,
  // y bileseni icin yan payindan elips gibi karistirilir: eksene dik kenarlarda pay tam olarak
  // o yonun payidir, pahli kenarlarda ikisinin arasinda kalir.
  std::vector<Point2D> normals(count);
  std::vector<double> offsets(count);
  for (std::size_t i = 0; i < count; ++i) {
    const Point2D & a = polygon[i];
    const Point2D & b = polygon[(i + 1) % count];
    const double length_m = distanceBetween(a, b);
    const Point2D normal{(b.y_m - a.y_m) / length_m, -(b.x_m - a.x_m) / length_m};
    const double margin_x_m = normal.x_m > 0.0 ? front_m : rear_m;
    normals[i] = normal;
    offsets[i] = normal.x_m * a.x_m + normal.y_m * a.y_m +
      std::hypot(margin_x_m * normal.x_m, side_m * normal.y_m);
  }
  // Yeni kose, kosede bulusan iki otelenmis kenar dogrusunun kesisimidir (2x2 dogrusal sistem).
  Polygon inflated(count);
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t previous = (i + count - 1) % count;
    const Point2D & n1 = normals[previous];
    const Point2D & n2 = normals[i];
    const double determinant = n1.x_m * n2.y_m - n1.y_m * n2.x_m;
    inflated[i] = {
      (offsets[previous] * n2.y_m - n1.y_m * offsets[i]) / determinant,
      (n1.x_m * offsets[i] - offsets[previous] * n2.x_m) / determinant};
  }
  return inflated;
}

/** Cokgen kenarlari uzerinde noktaya en yakin noktayi dondurur. */
Point2D closestPointOnPolygon(const Point2D & point, const Polygon & polygon)
{
  Point2D best = point;
  double best_distance_m = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const Point2D & a = polygon[i];
    const Point2D & b = polygon[(i + 1) % polygon.size()];
    const double dx_m = b.x_m - a.x_m;
    const double dy_m = b.y_m - a.y_m;
    const double length_squared_m2 = dx_m * dx_m + dy_m * dy_m;
    const double fraction = length_squared_m2 < kDegenerateLengthSquared_m2 ? 0.0 :
      std::clamp(
      ((point.x_m - a.x_m) * dx_m + (point.y_m - a.y_m) * dy_m) / length_squared_m2, 0.0, 1.0);
    const Point2D candidate{a.x_m + fraction * dx_m, a.y_m + fraction * dy_m};
    const double distance_m = distanceBetween(point, candidate);
    if (distance_m < best_distance_m) {
      best_distance_m = distance_m;
      best = candidate;
    }
  }
  return best;
}

}  // namespace agv_nav_core
