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

#ifndef AGV_RECOVERY__TURN_AROUND_HPP_
#define AGV_RECOVERY__TURN_AROUND_HPP_

#include <cstddef>
#include <vector>

#include "agv_nav_core/arc_collision.hpp"
#include "agv_nav_core/pivot_controller.hpp"
#include "agv_nav_core/types.hpp"

namespace agv_recovery
{

/** Yerinde donus kurtarmasinin ayarlari. */
struct TurnAroundParams
{
  double max_turn_rad{0.0};         /**< En fazla donus; tam arkasi pi [rad]. */
  double clearance_turn_rad{0.0};   /**< Engel son gorulduktan sonra donus [rad]. */
  double finish_tolerance_rad{0.0}; /**< Kalan aci bunun altina inince manevra biter [rad]. */
  agv_nav_core::PivotParams pivot;  /**< Donus hizi profili. */
  double angular_accel_rad_s2{0.0}; /**< Donus ivme siniri [rad/s^2]. */
  double stall_time_s{0.0};         /**< Komuta ragmen bu kadar donulmezse yon degisir [s]. */
  double stopped_rate_rad_s{0.0};   /**< Bunun altindaki olculen donme durmus sayilir [rad/s]. */
  int max_direction_changes{0};     /**< En fazla yon degisimi; asilirsa manevra basarisiz. */
  double timeout_s{0.0};            /**< Manevranin en uzun suresi [s]. */
  double strike_long_s{0.0};        /**< Sert sallanma: donus yonune vurus [s]; 0 = duz donus. */
  double strike_short_s{0.0};       /**< Ters yone vurus [s]. */
  double strike_rate_rad_s{0.0};    /**< Vurus donus hizi [rad/s]. */
  double strike_min_progress_rad{0.0}; /**< Bir cevrimde bundan az net donus zayiftir [rad]. */
};

/** Manevranin bir adimi. */
struct TurnAroundStep
{
  agv_nav_core::Twist2D command;  /**< Gonderilecek komut. */
  double turned_rad{0.0};         /**< Gecerli yonde donulen aci [rad]. */
  bool is_finished{false};        /**< Hedef aciya ulasildi. */
  bool has_failed{false};         /**< Iki yonde de donulemedi ya da sure doldu. */
  bool changed_direction{false};  /**< Bu adimda yon degisti. */
};

/**
 * Iki engel arasinda kalan robotu yerinde dondurur: engel en son goruldugu acidan sonra
 * clearance_turn kadar daha, en fazla max_turn (tam arkasi) kadar doner. Donus kesilirse bir kez
 * ters yone dener. Komutlar agv_collision_monitor'un kurtarma profilinden (sekizgen govde)
 * gecer; guvenligi o ve PLC saglar.
 */
class TurnAround
{
public:
  explicit TurnAround(const TurnAroundParams & params);
  void start(double direction, double yaw_rad);
  TurnAroundStep update(
    double yaw_rad, double measured_rate_rad_s, bool is_obstacle_seen, double dt_s);
  double direction() const;

private:
  void reverse(double yaw_rad);
  TurnAroundStep strike(TurnAroundStep step, double yaw_rad, double dt_s);

  TurnAroundParams params_;            /**< Ayarlar. */
  double direction_{1.0};              /**< +1 sola, -1 saga. */
  double last_yaw_rad_{0.0};           /**< Bir onceki adimin yaw'i. */
  double turned_rad_{0.0};             /**< Gecerli yonde donulen aci. */
  double last_seen_turn_rad_{0.0};     /**< Engelin en son goruldugu donus acisi. */
  double stall_elapsed_s_{0.0};        /**< Komuta ragmen donulmeyen sure [s]. */
  double elapsed_s_{0.0};              /**< Manevra suresi [s]. */
  int direction_changes_{0};           /**< Yapilan yon degisimi. */
  agv_nav_core::Twist2D last_command_; /**< Son komut. */
  double strike_elapsed_s_{0.0};       /**< Sallanma cevriminde gecen sure [s]. */
  double cycle_start_rad_{0.0};        /**< Cevrim basindaki net donus [rad]. */
  int weak_cycles_{0};                 /**< Art arda ilerletmeyen cevrim. */
};

/** Donusten sonraki kisa duz cikisin ayarlari. */
struct ForwardExitParams
{
  double distance_m{0.0};   /**< Gidilecek yol; 0 = cikis yok [m]. */
  double speed_mps{0.0};    /**< Ileri hiz [m/s]. */
  double clearance_m{0.0};  /**< Robot durunca onde kalmasi gereken bosluk [m]. */
  double timeout_s{0.0};    /**< Alan modu beklemesi dahil en uzun sure [s]. */
  double stop_margin_m{0.0};  /**< Durma yolu: bosluga bu kadar kala komut kesilir [m]. */
};

/** Duz cikisin bir adimi. */
struct ForwardExitStep
{
  agv_nav_core::Twist2D command;  /**< Gonderilecek komut. */
  double travelled_m{0.0};        /**< Baslangictan uzaklik [m]. */
  bool is_finished{false};        /**< Cikis bitti (yol tamam, on dolu ya da sure doldu). */
};

/**
 * Yerinde donusten sonra robotu onde yer oldugu kadar (en fazla distance) duz ilerletir; boylece
 * yeni plan engelin dibinden baslamaz. Onde clearance kadar bosluk kalacak sekilde durur.
 */
class ForwardExit
{
public:
  ForwardExit(const ForwardExitParams & params, const agv_nav_core::Pose2D & start);
  ForwardExitStep update(const agv_nav_core::Pose2D & pose, double front_free_m, double dt_s);

private:
  ForwardExitParams params_;      /**< Ayarlar. */
  agv_nav_core::Pose2D start_;    /**< Baslangic pozu (odom). */
  double elapsed_s_{0.0};         /**< Gecen sure [s]. */
};

double chooseTurnDirection(
  const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Polygon & footprint,
  const agv_nav_core::ArcParams & arc, std::size_t min_points, double rate_rad_s);
std::size_t countPointsInside(
  const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Polygon & polygon);
TurnAroundParams makeRelocalizeParams(
  const TurnAroundParams & base, double turn_rad, double rate_max_rad_s, double timeout_s);

}  // namespace agv_recovery

#endif  // AGV_RECOVERY__TURN_AROUND_HPP_
