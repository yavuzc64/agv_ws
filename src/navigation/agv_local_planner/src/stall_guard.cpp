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

#include "agv_local_planner/stall_guard.hpp"

#include <cmath>

namespace agv_local_planner
{

/** Sayaclari sifir olan denetimi kurar. */
StallGuard::StallGuard(const StallGuardParams & params)
: params_(params)
{
}

/** Yeni yolda sayaclari ve ilerleme referansini sifirlar. */
void StallGuard::reset()
{
  has_anchor_ = false;
  blocked_s_ = 0.0;
  idle_s_ = 0.0;
}

/**
 * Bir kontrol adimini isler. Robot ilerlediyse sayaclar sifirlanir; aksi halde tikali ve sifir
 * komut sureleri birikir. Sinir asilinca turu dondurur ve denetimi sifirlar.
 */
StallReason StallGuard::update(
  const agv_nav_core::Pose2D & pose, bool is_blocked, bool is_zero_command, double dt_s)
{
  const double turned_rad = std::remainder(pose.yaw_rad - anchor_.yaw_rad, 2.0 * M_PI);
  const bool has_progressed = !has_anchor_ ||
    std::hypot(pose.x_m - anchor_.x_m, pose.y_m - anchor_.y_m) >= params_.progress_distance_m ||
    std::abs(turned_rad) >= params_.progress_angle_rad;
  if (has_progressed) {
    anchor_ = pose;
    has_anchor_ = true;
    blocked_s_ = 0.0;
    idle_s_ = 0.0;
  }
  if (is_blocked) {
    blocked_s_ += dt_s;
  }
  idle_s_ = is_zero_command ? idle_s_ + dt_s : 0.0;
  StallReason reason = StallReason::NONE;
  if (blocked_s_ > params_.blocked_timeout_s) {
    reason = StallReason::BLOCKED;
  } else if (idle_s_ > params_.idle_timeout_s) {
    reason = StallReason::IDLE;
  }
  if (reason != StallReason::NONE) {
    reset();
  }
  return reason;
}

}  // namespace agv_local_planner
