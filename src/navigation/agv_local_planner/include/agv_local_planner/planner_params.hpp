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

#ifndef AGV_LOCAL_PLANNER__PLANNER_PARAMS_HPP_
#define AGV_LOCAL_PLANNER__PLANNER_PARAMS_HPP_

#include <string>

#include "agv_nav_core/pivot_controller.hpp"
#include "agv_nav_core/tracking_fsm.hpp"
#include "agv_nav_core/types.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace agv_local_planner
{

/** Yerel planlayicinin bir profilinin (FollowPath, ElevatorApproach) ayarlari. */
struct PlannerParams
{
  double max_linear_mps{0.0};          /**< Azami dogrusal hiz [m/s]. */
  double max_linear_wide_mps{0.0};     /**< Genis modda izin verilen azami hiz [m/s]. */
  double max_angular_rad_s{0.0};       /**< Izleme sirasinda azami donme hizi [rad/s]. */
  double max_lateral_accel_mps2{0.0};  /**< Azami yanal ivme [m/s^2]. */
  agv_nav_core::MotionLimits limits;   /**< Ivme ve teker sinirlari. */
  double lookahead_time_s{0.0};        /**< Lookahead suresi [s]. */
  double lookahead_min_m{0.0};         /**< En kisa lookahead [m]. */
  double lookahead_max_m{0.0};         /**< En uzun lookahead [m]. */
  agv_nav_core::PivotParams pivot;     /**< Yerinde donus kanunu. */
  agv_nav_core::TrackingParams tracking;  /**< Durum makinesi ayarlari. */
  bool drive_reverse{false};           /**< true: yol geri geri izlenir. */
  double envelope_horizon_m{0.0};      /**< Fren zarfinin baktigi yol uzunlugu [m]. */
  double stop_margin_m{0.0};           /**< Yol ustundeki engelden once birakilan pay [m]. */
  double approach_min_mps{0.0};        /**< Hedefe yanasmada taban hiz [m/s]. */
  double search_window_m{0.0};         /**< En yakin nokta arama penceresi [m]. */
  double goal_tolerance_m{0.0};        /**< Hedef denetleyici tolerans vermezse kullanilir [m]. */
  double goal_enter_margin_m{0.0};     /**< Frenden once tolerans icine girilen pay [m]. */
  double stopped_linear_mps{0.0};      /**< Bunun altindaki hiz durmus sayilir [m/s]. */
  double stopped_angular_rad_s{0.0};   /**< Bunun altindaki donme durmus sayilir [rad/s]. */
  bool use_zone_lookahead{true};       /**< Hiz maskesine ileri bakilsin mi. */
  std::string speed_mask_topic;        /**< Hiz maskesi konusu. */
  std::string speed_filter_info_topic; /**< Hiz filtresi bilgi konusu. */
  std::string debug_topic;             /**< PlannerDebug konusu. */
  std::string field_mode_topic;        /**< agv_manager alan modu konusu (hiz tavani). */
  double collision_sim_time_s{0.0};    /**< Komutun costmap'e karsi denendigi sure [s]. */
  int collision_sim_steps{0};          /**< O suredeki ornek sayisi. */
  double blocked_timeout_s{0.0};       /**< Ilerlemeden bu kadar tikali kalinirsa hata [s]. */
  double idle_timeout_s{0.0};          /**< Bu kadar sure komut uretilemezse hata [s]. */
  double progress_distance_m{0.0};     /**< Kilit sayaclarini sifirlayan yer degistirme [m]. */
  double progress_angle_rad{0.0};      /**< Kilit sayaclarini sifirlayan donus [rad]. */
  /** Robot simdiden olumcul hucredeyse (poz kaymasi) costmap komutu engellemez. */
  bool escape_from_lethal{true};
  double transform_tolerance_s{0.0};   /**< TF bekleme suresi [s]. */
  double pivot_stall_time_s{0.0};      /**< Pivot bu kadar donmezse diger yonden donulur [s]. */
  int boxed_in_flips{0};               /**< Bu kadar yon degisiminde kose kilidi bildirilir. */
  double boxed_in_reset_distance_m{0.0};  /**< Ilerleyince yon sayaci sifirlanir [m]. */
};

PlannerParams loadPlannerParams(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & plugin_name);

}  // namespace agv_local_planner

#endif  // AGV_LOCAL_PLANNER__PLANNER_PARAMS_HPP_
