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

#include "agv_recovery/gate_pass.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "agv_nav_core/geometry.hpp"

namespace agv_recovery
{

using agv_nav_core::Point2D;
using agv_nav_core::Twist2D;

namespace
{

/** Degeri [-limit, limit] araligina kirpar. */
double clampAbs(double value, double limit)
{
  return std::clamp(value, -limit, limit);
}

/** Degeri bir onceki degere en fazla max_step kadar yaklastirir. */
double rateLimit(double target, double previous, double max_step)
{
  return previous + std::clamp(target - previous, -max_step, max_step);
}

}  // namespace

SideDistances estimateSideDistances(
  const std::vector<Point2D> & points, double axis_error_rad, const GatePassParams & params)
{
  const double cos_e = std::cos(axis_error_rad);
  const double sin_e = std::sin(axis_error_rad);
  std::vector<double> left;
  std::vector<double> right;
  for (const Point2D & point : points) {
    const double along = point.x_m * cos_e + point.y_m * sin_e;
    const double lateral = -point.x_m * sin_e + point.y_m * cos_e;
    if (along < -params.window_back_m || along > params.window_front_m ||
      std::abs(lateral) > params.window_side_m)
    {
      continue;
    }
    (lateral > 0.0 ? left : right).push_back(std::abs(lateral));
  }
  SideDistances sides;
  const auto pick = [&params](std::vector<double> & values, bool & has, double & distance) {
      if (static_cast<int>(values.size()) < params.min_points) {
        return;
      }
      std::sort(values.begin(), values.end());
      const std::size_t rank = std::min<std::size_t>(
        values.size(), static_cast<std::size_t>(std::max(1, params.nearest_rank)));
      distance = values[rank - 1];
      has = true;
    };
  pick(left, sides.has_left, sides.left_m);
  pick(right, sides.has_right, sides.right_m);
  return sides;
}

bool isPathBlocked(
  const std::vector<Point2D> & points, double axis_error_rad, double remaining_m,
  const GatePassParams & params)
{
  const double cos_e = std::cos(axis_error_rad);
  const double sin_e = std::sin(axis_error_rad);
  const double reach_m = params.body_front_m + std::max(0.0, remaining_m);
  int count = 0;
  for (const Point2D & point : points) {
    const double along = point.x_m * cos_e + point.y_m * sin_e;
    const double lateral = -point.x_m * sin_e + point.y_m * cos_e;
    if (along > 0.0 && along <= reach_m && std::abs(lateral) < params.body_half_width_m) {
      ++count;
    }
  }
  return count >= std::max(1, params.nearest_rank);
}

GatePass::GatePass(
  const GatePassParams & params, const Point2D & from, const Point2D & to, bool is_reverse)
: params_(params), from_(from), to_(to), is_reverse_(is_reverse)
{
  length_m_ = std::hypot(to.x_m - from.x_m, to.y_m - from.y_m);
  axis_yaw_rad_ = std::atan2(to.y_m - from.y_m, to.x_m - from.x_m);
}

GatePassStep GatePass::finish(bool succeeded, const std::string & message, GatePassStep step) const
{
  step.command = {};
  step.is_finished = true;
  step.succeeded = succeeded;
  step.message = message;
  return step;
}

/**
 * Kontrol adimi. Yanal hata (sola pozitif = robot sola gitmeli) iki kaynaktan gelir: lidar
 * (sol-sag mesafe farkinin yarisi) ve A->B dogrusundan sapma. Iki taraf da gorunuyorsa lidar,
 * aksi halde dogru kullanilir; gecis blend_time ile yumusatilir. Kademeli kontrol: yanal PD,
 * yone eklenecek aciyi (sinirli) uretir; yon P kontrolu donme hizini bulur. Ilerleme hizi
 * yanal hata buyudukce duser.
 */
GatePassStep GatePass::update(const GatePassInput & raw_input)
{
  // Geri gidiste robot pi dondurulmus sanal cercevede ileri gider; nokta ve yon ona gore cevrilir.
  GatePassInput input = raw_input;
  if (is_reverse_) {
    input.pose.yaw_rad = agv_nav_core::normalizeAngle(input.pose.yaw_rad + M_PI);
    for (Point2D & point : input.points) {
      point = {-point.x_m, -point.y_m};
    }
  }
  GatePassStep step;
  elapsed_s_ += input.dt_s;
  const double dx = input.pose.x_m - from_.x_m;
  const double dy = input.pose.y_m - from_.y_m;
  const double ux = std::cos(axis_yaw_rad_);
  const double uy = std::sin(axis_yaw_rad_);
  step.progress_m = dx * ux + dy * uy;
  const double path_offset_m = ux * dy - uy * dx;   // yol eksenine gore sola pozitif konum
  const double heading_error = agv_nav_core::normalizeAngle(axis_yaw_rad_ - input.pose.yaw_rad);

  if (step.progress_m >= length_m_ - params_.finish_tolerance_m) {
    return finish(true, "gecit manevrasi bitti: B'ye varildi", step);
  }
  if (std::abs(heading_error) > params_.abort_heading_rad) {
    return finish(false, "yon hatasi cok buyuk: gecit ekseniyle hizali degil", step);
  }
  if (elapsed_s_ > params_.timeout_s) {
    return finish(false, "gecit manevrasi zaman asimi", step);
  }

  step.sides = estimateSideDistances(input.points, heading_error, params_);
  const double path_shift_m = -path_offset_m;
  const bool has_both = step.sides.has_left && step.sides.has_right;
  const double lidar_shift_m =
    has_both ? (step.sides.left_m - step.sides.right_m) / 2.0 : path_shift_m;
  // Acik alanda bir yanin bitmesi ya da ondeki duvarin yan sayilmasi lidari sinir disina tasir;
  // konum dogruyu gosteriyorsa lidar bir sure birakilir (saha 2026-12-02). Yolda gercek engel
  // (orn. kapanan kapi kanadi) varsa lidar birakilmaz.
  const double remaining_m = length_m_ - step.progress_m;
  const bool is_blocked = isPathBlocked(input.points, heading_error, remaining_m, params_);
  const bool is_implausible = remaining_m <= params_.fallback_within_m &&
    std::abs(lidar_shift_m) > params_.abort_shift_m &&
    std::abs(path_shift_m) <= params_.abort_shift_m;
  const bool was_rejected = reject_left_s_ > 0.0;
  if (is_blocked) {
    reject_left_s_ = 0.0;
  } else if (is_implausible) {
    reject_left_s_ = params_.fallback_hold_s;
  } else {
    reject_left_s_ = std::max(0.0, reject_left_s_ - input.dt_s);
  }
  step.is_lidar_rejected = reject_left_s_ > 0.0;
  if (step.is_lidar_rejected) {
    lidar_weight_ = 0.0;
    if (!was_rejected) {
      has_previous_ = false;   // kaynak degisimi turev sicramasi uretmesin
      shift_rate_ = 0.0;
    }
  } else {
    const double target_weight = has_both ? 1.0 : 0.0;
    const double blend_step = input.dt_s / std::max(params_.blend_time_s, 1e-3);
    lidar_weight_ += std::clamp(target_weight - lidar_weight_, -blend_step, blend_step);
  }
  step.lidar_weight = lidar_weight_;
  step.shift_m = lidar_weight_ * lidar_shift_m + (1.0 - lidar_weight_) * path_shift_m;
  if (std::abs(step.shift_m) > params_.abort_shift_m) {
    return finish(false, "ortalama hatasi cok buyuk", step);
  }

  if (has_previous_ && input.dt_s > 1e-6) {
    const double raw_rate = (step.shift_m - previous_shift_m_) / input.dt_s;
    shift_rate_ += (raw_rate - shift_rate_) * std::min(1.0, input.dt_s / 0.2);
  }
  previous_shift_m_ = step.shift_m;
  has_previous_ = true;

  stall_elapsed_s_ += input.dt_s;
  if (stall_elapsed_s_ >= params_.stall_time_s) {
    if (step.progress_m - stall_reference_m_ < params_.stall_progress_m) {
      return finish(false, "ilerleme yok (monitor durduruyor ya da robot sikisti)", step);
    }
    stall_reference_m_ = step.progress_m;
    stall_elapsed_s_ = 0.0;
  }

  const double offset = clampAbs(
    params_.shift_kp * step.shift_m + params_.shift_kd * shift_rate_,
    params_.max_heading_offset_rad);
  const double slow = std::clamp(
    1.0 - std::abs(step.shift_m) / std::max(params_.slow_shift_m, 1e-3),
    params_.min_speed_fraction, 1.0);
  const double speed_target = params_.speed_mps * slow;
  // Monitor komutu sabit yay varsayip ileri tahmin eder: yavasken ayni donme hizi cok keskin bir
  // yay demektir ve yan duvara carpacak gorunur. Donme hizi egrilik x hiz ile sinirlanir; hedef
  // hiz kullanilir ki duruktan kalkarken donme hic sifira inmesin.
  const double omega_limit = params_.max_curvature_per_m > 0.0 ?
    std::min(params_.max_omega_rad_s, params_.max_curvature_per_m *
      std::max(speed_target, std::abs(last_command_.linear_mps))) :
    params_.max_omega_rad_s;
  const double omega_target = clampAbs(
    params_.heading_gain * (heading_error + offset), omega_limit);
  step.command.linear_mps = rateLimit(
    speed_target, last_command_.linear_mps, params_.accel_mps2 * input.dt_s);
  step.command.angular_rad_s = rateLimit(
    omega_target, last_command_.angular_rad_s, params_.alpha_rad_s2 * input.dt_s);
  last_command_ = step.command;
  if (is_reverse_) {
    step.command.linear_mps = -step.command.linear_mps;
  }
  return step;
}

}  // namespace agv_recovery
