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

#ifndef AGV_RECOVERY__GATE_PASS_HPP_
#define AGV_RECOVERY__GATE_PASS_HPP_

#include <string>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_recovery
{

/** Gecit manevrasinin ayarlari (plan Faz 21). Hiz ve kazanclar TAHMIN, sahada ayarlanir. */
struct GatePassParams
{
  double speed_mps{0.15};            /**< Azami ilerleme hizi [m/s] (kullanici, 2026-11-24). */
  double accel_mps2{0.2};            /**< Hiz degisim siniri [m/s^2]. */
  double max_omega_rad_s{0.25};      /**< Azami donme hizi [rad/s]. */
  double alpha_rad_s2{0.8};          /**< Donme hizi degisim siniri [rad/s^2]. */
  double heading_gain{1.5};          /**< Yon hatasi kazanci [1/s]. */
  double max_curvature_per_m{0.0};   /**< Donme hizi <= egrilik x hiz [1/m]; 0 = sinir yok. */
  double shift_kp{3.0};              /**< Yanal hata -> yon farki kazanci [rad/m]. */
  double shift_kd{0.5};              /**< Yanal hata turevi kazanci [rad/(m/s)]. */
  double max_heading_offset_rad{0.3};  /**< Yanal duzeltmenin yone ekledigi en buyuk aci [rad]. */
  double slow_shift_m{0.07};         /**< Ortalama hatasi bu kadarken hiz asgariye iner [m]. */
  double min_speed_fraction{0.3};    /**< Hizin asgari orani (hata buyukken). */
  double window_back_m{0.30};        /**< Yan duvar penceresi: robotun arkasi [m]. */
  double window_front_m{0.80};       /**< Yan duvar penceresi: robotun onu [m]. */
  double window_side_m{1.0};         /**< Bundan uzak yan noktalar yok sayilir [m]. */
  int min_points{4};                 /**< Bir tarafi gecerli saymak icin en az nokta. */
  int nearest_rank{3};               /**< Taraf mesafesi: en yakin bu siradaki nokta. */
  double blend_time_s{0.4};          /**< Lidar ile yol takibi arasi gecis suresi [s]. */
  double finish_tolerance_m{0.05};   /**< B'ye bu kadar kalinca manevra biter [m]. */
  double abort_shift_m{0.25};        /**< Ortalama hatasi bunu asarsa manevra iptal [m]. */
  /** B'ye bu kadar kalmisken lidar kestirimi sinir disi ise yol dogrusu izlenir [m]; 0 kapali. */
  double fallback_within_m{0.0};
  double fallback_hold_s{2.0};       /**< Reddedilen lidara yeniden guvenmeden once bekleme [s]. */
  double body_half_width_m{0.30};    /**< Geri dusme koridorunun yarim eni [m]. */
  double body_front_m{0.30};         /**< Govde on kenarinin base_link'e uzakligi [m]. */
  double abort_heading_rad{0.6};     /**< Yon hatasi bunu asarsa iptal (pivot yok) [rad]. */
  double stall_time_s{4.0};          /**< Bu surede ilerleme olmazsa iptal [s]. */
  double stall_progress_m{0.02};     /**< Stall suresinde gereken en az ilerleme [m]. */
  double timeout_s{40.0};            /**< Manevranin en uzun suresi [s]. */
};

/** Bir kontrol adiminin girdileri. */
struct GatePassInput
{
  agv_nav_core::Pose2D pose;                      /**< Robot pozu, A ve B ile ayni cercevede. */
  std::vector<agv_nav_core::Point2D> points;      /**< Lidar noktalari, base_link'te. */
  double dt_s{0.0};                               /**< Onceki adimdan beri gecen sure [s]. */
};

/** Yan duvar mesafelerinin lidar kestirimi. */
struct SideDistances
{
  bool has_left{false};       /**< Sol taraf gecerli mi. */
  bool has_right{false};      /**< Sag taraf gecerli mi. */
  double left_m{0.0};         /**< Sol duvar uzakligi (yol eksenine dik) [m]. */
  double right_m{0.0};        /**< Sag duvar uzakligi [m]. */
};

/** Bir kontrol adiminin sonucu. */
struct GatePassStep
{
  agv_nav_core::Twist2D command;   /**< Gonderilecek komut. */
  bool is_finished{false};         /**< Manevra bitti. */
  bool succeeded{false};           /**< B'ye varildi. */
  std::string message;             /**< Bitis nedeni. */
  double progress_m{0.0};          /**< A'dan beri yol ekseni boyunca ilerleme [m]. */
  double shift_m{0.0};             /**< Yanal hata, sola pozitif (robot sola gitmeli) [m]. */
  double lidar_weight{0.0};        /**< Lidar kestiriminin agirligi (0 yol takibi, 1 lidar). */
  SideDistances sides;             /**< Lidar yan mesafeleri. */
  bool is_lidar_rejected{false};   /**< Lidar sinir disi bulundu, yol dogrusu izleniyor. */
};

/**
 * Iki sol/sag engelin (kapi kasasi, duvar) ortasindan A'dan B'ye duz gecis (ROS'suz). Yan
 * mesafeler yol eksenine gore olculur; iki taraf da gorunuyorsa ortalama lidarla, aksi halde
 * A->B dogrusundan (konum bilgisinden) yapilir ve gecis yumusatilir. Pivot yoktur: yon hatasi
 * buyukse manevra baslamadan iptal edilir. Faz 22'deki gecit cikis kurtarmasi da bunu kullanir.
 */
class GatePass
{
public:
  /**
   * from ve to ayni cercevede, yol ekseninin uclaridir. is_reverse true ise robot eksen boyunca
   * GERI gider (arkasi to'ya bakar): oyuncu cikisinda robot cikisa degil ters yone bakiyorsa.
   * Geri giderken lidar yalniz yanlari gorur; hesap robotu pi dondurulmus sanal cerceveye alarak
   * yapilir, boylece ileri gidisle ayni kontrolcu kullanilir.
   */
  GatePass(
    const GatePassParams & params, const agv_nav_core::Point2D & from,
    const agv_nav_core::Point2D & to, bool is_reverse = false);
  GatePassStep update(const GatePassInput & input);

private:
  GatePassStep finish(bool succeeded, const std::string & message, GatePassStep step) const;

  GatePassParams params_;
  agv_nav_core::Point2D from_;
  agv_nav_core::Point2D to_;
  bool is_reverse_{false};
  double length_m_{0.0};
  double axis_yaw_rad_{0.0};
  agv_nav_core::Twist2D last_command_;
  double lidar_weight_{0.0};
  double reject_left_s_{0.0};
  double previous_shift_m_{0.0};
  double shift_rate_{0.0};
  bool has_previous_{false};
  double elapsed_s_{0.0};
  double stall_elapsed_s_{0.0};
  double stall_reference_m_{0.0};
};

/**
 * Yol eksenine gore sol ve sag yan mesafeleri bulur: noktalar eksene gore donderilir, pencereye
 * dusenlerden her taraf icin en yakin nearest_rank'inci nokta alinir (tek aykiri nokta, orn. bir
 * bacak, mesafeyi bozmaz).
 */
SideDistances estimateSideDistances(
  const std::vector<agv_nav_core::Point2D> & points, double axis_error_rad,
  const GatePassParams & params);

/**
 * Govdenin B'ye kadar supurecegi koridorda (yol eksenine gore |yanal| < body_half_width_m, on
 * kenarin B'de varacagi yere kadar) en az nearest_rank nokta var mi bakar. B'nin otesindeki duvar
 * sayilmaz.
 */
bool isPathBlocked(
  const std::vector<agv_nav_core::Point2D> & points, double axis_error_rad, double remaining_m,
  const GatePassParams & params);

}  // namespace agv_recovery

#endif  // AGV_RECOVERY__GATE_PASS_HPP_
