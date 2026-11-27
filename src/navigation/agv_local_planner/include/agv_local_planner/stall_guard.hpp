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

#ifndef AGV_LOCAL_PLANNER__STALL_GUARD_HPP_
#define AGV_LOCAL_PLANNER__STALL_GUARD_HPP_

#include "agv_nav_core/types.hpp"

namespace agv_local_planner
{

/** Sessiz kilit denetiminin ayarlari. */
struct StallGuardParams
{
  double blocked_timeout_s{0.0};    /**< Ilerlemeden biriken tikali sure siniri [s]. */
  double idle_timeout_s{0.0};       /**< Kesintisiz sifir komut siniri [s]. */
  double progress_distance_m{0.0};  /**< Bu kadar yer degistirme ilerleme sayilir [m]. */
  double progress_angle_rad{0.0};   /**< Bu kadar donus ilerleme sayilir [rad]. */
};

/** Kilidin turu. */
enum class StallReason
{
  NONE,     /**< Kilit yok. */
  BLOCKED,  /**< Komut costmap yuzunden kesiliyor ve robot ilerlemiyor. */
  IDLE,     /**< Controller komut uretmiyor ve robot ilerlemiyor. */
};

/**
 * Controller'in hata vermeden yerinde kalmasini onler (ROS'suz). Sayaclar yalniz robot gercekten
 * yer degistirince sifirlanir: arada tek bir serbest komut cikmasi kilidi gizlemez.
 */
class StallGuard
{
public:
  explicit StallGuard(const StallGuardParams & params = {});
  void reset();
  StallReason update(
    const agv_nav_core::Pose2D & pose, bool is_blocked, bool is_zero_command, double dt_s);

private:
  StallGuardParams params_;       /**< Ayarlar. */
  agv_nav_core::Pose2D anchor_;   /**< Son ilerlemenin pozu. */
  bool has_anchor_{false};        /**< anchor_ gecerli mi. */
  double blocked_s_{0.0};         /**< anchor_'dan beri tikali sure [s]. */
  double idle_s_{0.0};            /**< Kesintisiz sifir komut suresi [s]. */
};

}  // namespace agv_local_planner

#endif  // AGV_LOCAL_PLANNER__STALL_GUARD_HPP_
