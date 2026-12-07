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

#include "agv_recovery/turn_around.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "agv_nav_core/geometry.hpp"
#include "agv_nav_core/slew_limiter.hpp"

namespace agv_recovery
{

using agv_nav_core::Point2D;
using agv_nav_core::Twist2D;

/** Manevrayi verilen ayarlarla kurar. */
TurnAround::TurnAround(const TurnAroundParams & params)
: params_(params)
{
}

/** Manevrayi verilen yonde (+1 sola, -1 saga) ve gecerli yaw'dan baslatir. */
void TurnAround::start(double direction, double yaw_rad)
{
  direction_ = direction >= 0.0 ? 1.0 : -1.0;
  last_yaw_rad_ = yaw_rad;
  turned_rad_ = 0.0;
  last_seen_turn_rad_ = 0.0;
  stall_elapsed_s_ = 0.0;
  elapsed_s_ = 0.0;
  direction_changes_ = 0;
  last_command_ = {};
  strike_elapsed_s_ = 0.0;
  cycle_start_rad_ = 0.0;
  weak_cycles_ = 0;
}

/** Gecerli donus yonunu dondurur. */
double TurnAround::direction() const
{
  return direction_;
}

/** Yonu ters cevirir; donulen aci ve engel acisi yeni yon icin sifirdan sayilir. */
void TurnAround::reverse(double yaw_rad)
{
  direction_ = -direction_;
  ++direction_changes_;
  last_yaw_rad_ = yaw_rad;
  turned_rad_ = 0.0;
  last_seen_turn_rad_ = 0.0;
  stall_elapsed_s_ = 0.0;
  strike_elapsed_s_ = 0.0;
  cycle_start_rad_ = 0.0;
  weak_cycles_ = 0;
}

/**
 * Sert sallanma adimi: donus yonune uzun, tersine kisa vurus; net aci donus yonunde birikir. Iki
 * cevrim art arda ilerletmezse yon bir kez degisir, sonra manevra basarisiz olur.
 */
TurnAroundStep TurnAround::strike(TurnAroundStep step, double yaw_rad, double dt_s)
{
  strike_elapsed_s_ += dt_s;
  const double period_s = params_.strike_long_s + params_.strike_short_s;
  if (strike_elapsed_s_ >= period_s) {
    strike_elapsed_s_ -= period_s;
    const bool is_weak = turned_rad_ - cycle_start_rad_ < params_.strike_min_progress_rad;
    weak_cycles_ = is_weak ? weak_cycles_ + 1 : 0;
    cycle_start_rad_ = turned_rad_;
    if (weak_cycles_ >= 2) {
      if (direction_changes_ >= params_.max_direction_changes) {
        step.has_failed = true;
        last_command_ = {};
        return step;
      }
      reverse(yaw_rad);
      step.changed_direction = true;
      step.turned_rad = 0.0;
    }
  }
  const double sign = strike_elapsed_s_ < params_.strike_long_s ? 1.0 : -1.0;
  last_command_ = {0.0, direction_ * sign * params_.strike_rate_rad_s};
  step.command = last_command_;
  return step;
}

/**
 * Bir adim: donulen aciyi gunceller, hedef aciyi (engelden sonra clearance_turn, en fazla
 * max_turn) yeniden hesaplar ve karekok profilli donus komutunu uretir. Robot komuta ragmen
 * donmuyorsa once yon degistirir, sonra basarisiz olur.
 */
TurnAroundStep TurnAround::update(
  double yaw_rad, double measured_rate_rad_s, bool is_obstacle_seen, double dt_s)
{
  TurnAroundStep step;
  // Donulen aci, yaw farklarinin donus yonundeki toplamidir; aci sarmasi her adimda cozulur.
  turned_rad_ += agv_nav_core::normalizeAngle(yaw_rad - last_yaw_rad_) * direction_;
  last_yaw_rad_ = yaw_rad;
  elapsed_s_ += dt_s;
  if (is_obstacle_seen) {
    last_seen_turn_rad_ = std::max(last_seen_turn_rad_, turned_rad_);
  }
  const double target_rad =
    std::min(params_.max_turn_rad, last_seen_turn_rad_ + params_.clearance_turn_rad);
  const double remaining_rad = target_rad - turned_rad_;
  step.turned_rad = turned_rad_;
  if (remaining_rad <= params_.finish_tolerance_rad) {
    step.is_finished = true;
    last_command_ = {};
    return step;
  }
  if (elapsed_s_ > params_.timeout_s) {
    step.has_failed = true;
    last_command_ = {};
    return step;
  }
  if (params_.strike_long_s > 0.0) {
    return strike(step, yaw_rad, dt_s);
  }
  const bool is_commanding = std::abs(last_command_.angular_rad_s) >= params_.pivot.min_rate_rad_s;
  const bool is_turning = std::abs(measured_rate_rad_s) >= params_.stopped_rate_rad_s;
  stall_elapsed_s_ = is_commanding && !is_turning ? stall_elapsed_s_ + dt_s : 0.0;
  if (stall_elapsed_s_ > params_.stall_time_s) {
    if (direction_changes_ >= params_.max_direction_changes) {
      step.has_failed = true;
      last_command_ = {};
      return step;
    }
    reverse(yaw_rad);
    step.changed_direction = true;
    step.turned_rad = 0.0;
  }
  const double target_rate_rad_s =
    direction_ * agv_nav_core::computePivotRate(std::max(remaining_rad, 0.0), params_.pivot);
  const double max_step = params_.angular_accel_rad_s2 * dt_s;
  last_command_ = {0.0, last_command_.angular_rad_s + std::clamp(
      target_rate_rad_s - last_command_.angular_rad_s, -max_step, max_step)};
  step.command = last_command_;
  return step;
}

/**
 * Yerinde donus yonunu secer: iki yon icin sekizgen govdeyle kapali form carpisma suresi
 * hesaplanir, daha uzun olan secilir. Esitse (ikisi de serbest) en yakin engelin tarafina
 * donulur: yerinde donuste o nokta robot cercevesinde govdenin onune dogru kayar, yani
 * yan yuzden uzaklasir.
 */
double chooseTurnDirection(
  const std::vector<Point2D> & points, const agv_nav_core::Polygon & footprint,
  const agv_nav_core::ArcParams & arc, std::size_t min_points, double rate_rad_s)
{
  const double left_s =
    agv_nav_core::findCriticalTime(points, {0.0, rate_rad_s}, footprint, arc, min_points).time_s;
  const double right_s =
    agv_nav_core::findCriticalTime(points, {0.0, -rate_rad_s}, footprint, arc, min_points).time_s;
  if (left_s != right_s) {
    return left_s > right_s ? 1.0 : -1.0;
  }
  double nearest_m = std::numeric_limits<double>::infinity();
  double side = 1.0;
  for (const Point2D & point : points) {
    const double radius_m = std::hypot(point.x_m, point.y_m);
    if (radius_m < nearest_m) {
      nearest_m = radius_m;
      side = point.y_m >= 0.0 ? 1.0 : -1.0;
    }
  }
  return side;
}

/**
 * Yeniden konumlanma donusunun ayarlarini kurar: engelden bagimsiz sabit turn_rad donulur (en
 * fazla ve temizlik acisi ayni), hiz rate_max ile sinirlanir; diger ayarlar base'den gelir.
 */
TurnAroundParams makeRelocalizeParams(
  const TurnAroundParams & base, double turn_rad, double rate_max_rad_s, double timeout_s)
{
  TurnAroundParams params = base;
  params.max_turn_rad = turn_rad;
  params.clearance_turn_rad = turn_rad;
  params.pivot.max_rate_rad_s = std::min(base.pivot.max_rate_rad_s, rate_max_rad_s);
  params.timeout_s = timeout_s;
  params.strike_long_s = 0.0;  // yeniden konumlanma taramasi icin donus yavas kalir
  return params;
}

/** Cikisi verilen baslangic pozundan kurar. */
ForwardExit::ForwardExit(const ForwardExitParams & params, const agv_nav_core::Pose2D & start)
: params_(params), start_(start)
{
}

/** Bir adim: yol tamamlandiysa, ondeki yer bittiyse ya da sure dolduysa biter; yoksa ilerler. */
ForwardExitStep ForwardExit::update(
  const agv_nav_core::Pose2D & pose, double front_free_m, double dt_s)
{
  elapsed_s_ += dt_s;
  ForwardExitStep step;
  step.travelled_m = std::hypot(pose.x_m - start_.x_m, pose.y_m - start_.y_m);
  const double remaining_m = params_.distance_m - step.travelled_m;
  if (remaining_m <= 0.0 || elapsed_s_ >= params_.timeout_s ||
    front_free_m <= params_.clearance_m + params_.stop_margin_m)
  {
    step.is_finished = true;
    return step;
  }
  step.command = {params_.speed_mps, 0.0};
  return step;
}

/** Cokgenin icine dusen nokta sayisini dondurur. */
std::size_t countPointsInside(
  const std::vector<Point2D> & points, const agv_nav_core::Polygon & polygon)
{
  std::size_t count = 0;
  for (const Point2D & point : points) {
    if (agv_nav_core::isPointInPolygon(point, polygon)) {
      ++count;
    }
  }
  return count;
}

}  // namespace agv_recovery
