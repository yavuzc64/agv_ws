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

#ifndef AGV_RECOVERY__STUCK_LADDER_HPP_
#define AGV_RECOVERY__STUCK_LADDER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "agv_nav_core/recovery_primitives.hpp"
#include "agv_nav_core/types.hpp"

namespace agv_recovery
{

/** Takilma merdiveninin ayarlari (tasarim 6.4, 6.6). */
struct LadderParams
{
  agv_nav_core::PrimitiveParams primitive;  /**< Acik cevrim manevra ayarlari. */
  double backup_distance_m{0.0};    /**< R2 en uzun geri gelme [m]; iz uzunlugunu asamaz. */
  double backup_speed_mps{0.0};     /**< R2 geri hiz buyuklugu [m/s]. */
  double backup_lookahead_m{0.0};   /**< R2 ileri bakis [m]. */
  double backup_tolerance_m{0.0};   /**< Izin sonuna bu kadar kalinca R2 biter [m]. */
  double release_distance_m{0.0};   /**< Kurtulmus sayilmak icin gereken yer degistirme [m]. */
  double alarm_grace_s{0.0};        /**< Manevra basinda eski takilma alarmi yok sayilir [s]. */
  /** R4 ve R6 icin kurtulma esigi [m]; bu manevralar az yer degistirir. 0: release_distance_m. */
  double weak_release_distance_m{0.0};
  double primitive_timeout_s{0.0};  /**< Bir manevranin en uzun suresi [s]. */
  int max_attempts_per_step{1};     /**< Bir basamak en fazla kac kez denenir. */
  bool burst_enabled{false};        /**< R5 siraya girsin mi (bilerek kapali baslar). */
  double burst_detection_delay_s{0.0};  /**< R5 kurtulma algilama gecikmesi [s]. */
  double burst_decel_mps2{0.0};     /**< R5 sonrasi fren ivmesi [m/s^2]. */
  double burst_margin_m{0.0};       /**< R5 serbest mesafe payi [m]. */
};

/** Bir kontrol adiminin girdileri. */
struct LadderInput
{
  agv_nav_core::Pose2D pose;        /**< odom cercevesinde poz. */
  double yaw_rate_rad_s{0.0};       /**< Olculen donme hizi (EKF, gyro agirlikli) [rad/s]. */
  bool is_stuck_alarm{false};       /**< agv_motion_health su an takilma bildiriyor mu. */
  double front_free_m{0.0};         /**< Onde govde koridorundaki serbest mesafe [m]. */
  double dt_s{0.0};                 /**< Bir onceki adimdan beri gecen sure [s]. */
};

/** Bir kontrol adiminin sonucu. */
struct LadderStep
{
  agv_nav_core::Twist2D command;    /**< Gonderilecek komut. */
  agv_nav_core::Primitive primitive{agv_nav_core::Primitive::R0_STOP};  /**< Suren basamak. */
  int attempt{1};                   /**< Basamagin kacinci denemesi. */
  double distance_m{0.0};           /**< Basamak basindan beri en buyuk yer degistirme [m]. */
  double turned_rad{0.0};           /**< Basamak basindan beri donulen aci [rad]. */
  bool is_finished{false};          /**< Merdiven bitti (kurtuldu ya da yardim gerekli). */
  bool freed{false};                /**< Robot kurtuldu. */
  bool started_step{false};         /**< Bu adimda yeni bir basamak basladi. */
  std::string message;              /**< Bitis ya da basamak aciklamasi. */
};

/**
 * Takilma sinifina gore manevra merdivenini yurutur (ROS'suz). Her basamaktan sonra kurtulma
 * olculur: basamak boyunca en buyuk yer degistirme release_distance'i asti ve takilma alarmi
 * (ilk alarm_grace haric) gelmedi. R0 (dur) ve R3 (caster salinimi) hazirlik basamaklaridir;
 * kurtulma saymaz. R7'ye gelinirse merdiven yardim gerekli olarak biter.
 */
class StuckLadder
{
public:
  StuckLadder(
    const LadderParams & params, uint8_t classification,
    const std::vector<agv_nav_core::Pose2D> & reversed_trail);
  /** Verilen basamak sirasini yurutur (operatorun tek manevra istegi). */
  StuckLadder(
    const LadderParams & params, std::vector<agv_nav_core::Primitive> ladder,
    const std::vector<agv_nav_core::Pose2D> & reversed_trail);
  LadderStep update(const LadderInput & input);
  const std::vector<agv_nav_core::Primitive> & ladder() const;

private:
  void startStep(const agv_nav_core::Pose2D & pose);
  agv_nav_core::PrimitiveCommand computeBacktrack(const agv_nav_core::Pose2D & pose);
  agv_nav_core::PrimitiveCommand computeWheelTest(const LadderInput & input);
  bool isPreparationStep() const;
  LadderStep finish(bool freed, const std::string & message);

  LadderParams params_;                          /**< Ayarlar. */
  std::vector<agv_nav_core::Primitive> ladder_;  /**< Basamak sirasi. */
  std::vector<agv_nav_core::Pose2D> trail_;      /**< R2 icin ters iz, yeniden eskiye. */
  std::size_t step_index_{0};                    /**< Suren basamak. */
  int attempt_{1};                               /**< Basamagin denemesi. */
  bool step_pending_{true};                      /**< Yeni basamak bir sonraki adimda baslar. */
  double elapsed_s_{0.0};                        /**< Basamak suresi [s]. */
  agv_nav_core::Pose2D start_pose_;              /**< Basamak basindaki poz. */
  double max_distance_m_{0.0};                   /**< Basamakta en buyuk yer degistirme [m]. */
  double turned_rad_{0.0};                       /**< Basamakta donulen aci [rad]. */
  double last_yaw_rad_{0.0};                     /**< Onceki adimin yaw'i. */
  bool alarm_seen_{false};                       /**< Basamakta takilma alarmi goruldu. */
  std::size_t trail_index_{0};                   /**< R2 izdeki ilerleme. */
  double left_response_rad_{0.0};                /**< R6 sol darbede donulen aci [rad]. */
  double right_response_rad_{0.0};               /**< R6 sag darbede donulen aci [rad]. */
  bool is_finished_{false};                      /**< Merdiven bitti. */
};

}  // namespace agv_recovery

#endif  // AGV_RECOVERY__STUCK_LADDER_HPP_
