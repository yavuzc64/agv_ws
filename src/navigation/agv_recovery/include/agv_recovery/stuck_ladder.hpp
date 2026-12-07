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
#include <functional>
#include <optional>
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
  /** R2 geri giderken en buyuk egrilik [1/m]; 0: sinirsiz. */
  double backup_max_curvature_per_m{0.0};
  /** R2 once izin yonune bu hizla yerinde doner [rad/s]; 0: donmeden geri gider. */
  double backup_align_rate_rad_s{0.0};
  double release_distance_m{0.0};   /**< Kurtulmus sayilmak icin gereken yer degistirme [m]. */
  /** R4 ve R6 icin kurtulma esigi [m]; bu manevralar az yer degistirir. 0: release_distance_m. */
  double weak_release_distance_m{0.0};
  double primitive_timeout_s{0.0};  /**< Bir manevranin en uzun suresi [s]. */
  int max_attempts_per_step{1};     /**< Bir basamak en fazla kac kez denenir. */
  /** R4 ileri hamlesinde yonelinecek yon, merdiven basindaki yone gore [rad]. */
  double heading_offset_rad{0.0};
  double heading_gain_per_s{0.0};   /**< Yon hatasindan donme hizi kazanci [1/s]. */
  double heading_max_rate_rad_s{0.0};  /**< Yonelmenin en buyuk donme hizi [rad/s]; 0: yok. */
  /** Hokuyo alan modu hazir olana kadar basamak suresinin en fazla bekletilmesi [s]; 0: yok. */
  double field_wait_max_s{0.0};
  /** Bunun altindaki dogrusal komut yerinde donus sayilir; monitor ile ayni [m/s]. */
  double pivot_linear_threshold_mps{0.05};
  /** R4 sonunda onde kalmasi istenen bosluk [m]; 0: R4 bosluga gore kisaltilmaz. */
  double rock_front_clearance_m{0.0};
  double rock_slip_allowance_m{0.0};  /**< Patinajda gidilmeyen yol payi [m]. */
  double rock_min_forward_time_s{0.0};  /**< Bir ileri hamlenin en kisa suresi [s]. */
};

/** Hokuyo alan modunun merdiven icin anlami. */
enum class FieldState
{
  UNKNOWN,  /**< Bilgi yok ya da PLC hatasi: monitor beklemez. */
  DRIVE,    /**< Normal ya da genis: yerinde donus pivot modunu bekler. */
  PIVOT,    /**< Pivot: ilerleme, modun kapanmasini bekler. */
};

/** Bir kontrol adiminin girdileri. */
struct LadderInput
{
  agv_nav_core::Pose2D pose;        /**< odom cercevesinde poz. */
  double yaw_rate_rad_s{0.0};       /**< Olculen donme hizi (EKF, gyro agirlikli) [rad/s]. */
  bool is_stuck_alarm{false};       /**< agv_motion_health su an takilma bildiriyor mu. */
  double dt_s{0.0};                 /**< Bir onceki adimdan beri gecen sure [s]. */
  /** Teker odometrisinin ileri hizi [m/s]; yoksa R2 yolu komuttan hesaplanir. */
  std::optional<double> wheel_speed_mps;
  FieldState field_state{FieldState::UNKNOWN};  /**< Onayli alan modu. */
  /** Basamak basindan beri lidarla olculen yer degistirme [m]; olculemezse deger yoktur. */
  std::function<std::optional<double>()> measure_lidar_distance;
  /** Govde on kenari ile ondeki en yakin engel [m]; tarama yoksa deger yoktur. */
  std::optional<double> front_free_m;
};

/** Bir kontrol adiminin sonucu. */
struct LadderStep
{
  agv_nav_core::Twist2D command;    /**< Gonderilecek komut. */
  agv_nav_core::Primitive primitive{agv_nav_core::Primitive::R0_STOP};  /**< Suren basamak. */
  int attempt{1};                   /**< Basamagin kacinci denemesi. */
  double distance_m{0.0};           /**< Basamak basindan beri en buyuk yer degistirme [m]. */
  double turned_rad{0.0};           /**< Basamak basindan beri donulen aci [rad]. */
  /** Son biten basamagin lidarla olculen yer degistirmesi [m]. */
  std::optional<double> lidar_distance_m;
  bool is_finished{false};          /**< Merdiven bitti (kurtuldu ya da yardim gerekli). */
  bool freed{false};                /**< Robot kurtuldu. */
  bool started_step{false};         /**< Bu adimda yeni bir basamak basladi. */
  std::string message;              /**< Bitis ya da basamak aciklamasi. */
  double rock_forward_s{0.0};       /**< R4 ilk ileri hamle suresi [s]. */
  double rock_second_s{0.0};        /**< R4 uzun ileri hamle suresi [s]; 0: yok. */
};

/**
 * Takilma sinifina gore manevra merdivenini yurutur (ROS'suz). Her basamaktan sonra kurtulma
 * olculur: lidarla yer degistirme release_distance'i asti ve basamak bitiminde takilma alarmi
 * yok. Odometri patinajda yanilttigi icin lidar olcemezse kurtulma sayilmaz.
 * R7'ye gelinirse merdiven yardim gerekli olarak biter.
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
  void steerTowardPath(const LadderInput & input, agv_nav_core::Twist2D * command) const;
  agv_nav_core::Twist2D waitForFieldMode(
    const LadderInput & input, const agv_nav_core::Twist2D & command);
  std::optional<double> measureStep(const LadderInput & input);
  bool isPreparationStep() const;
  LadderStep finish(bool freed, const std::string & message);

  LadderParams params_;                          /**< Ayarlar. */
  agv_nav_core::PrimitiveParams step_primitive_;  /**< Suren basamagin manevra ayarlari. */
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
  std::optional<double> target_yaw_rad_;         /**< Yol yonu, odom cercevesinde [rad]. */
  std::size_t trail_index_{0};                   /**< R2 izdeki ilerleme. */
  bool is_aligned_{false};                       /**< R2 izin yonune hizalandi. */
  double trail_length_m_{0.0};                   /**< R2 icin kullanilabilir iz uzunlugu [m]. */
  double wheel_path_m_{0.0};                     /**< R2 basamaginda alinan teker yolu [m]. */
  double last_linear_mps_{0.0};                  /**< Son uygulanan dogrusal komut [m/s]. */
  double field_wait_s_{0.0};                     /**< Basamakta alan modu beklemesi [s]. */
  std::optional<double> lidar_distance_m_;       /**< Son biten basamagin lidar olcumu [m]. */
  double left_response_rad_{0.0};                /**< R6 sol darbede donulen aci [rad]. */
  double right_response_rad_{0.0};               /**< R6 sag darbede donulen aci [rad]. */
  double front_wait_s_{0.0};                     /**< R4 oncesi on bosluk icin beklenen sure [s]. */
  static constexpr double kFrontWaitMax_s = 1.0; /**< On bosluk en cok bu kadar beklenir [s]. */
  bool is_finished_{false};                      /**< Merdiven bitti. */
};

}  // namespace agv_recovery

#endif  // AGV_RECOVERY__STUCK_LADDER_HPP_
