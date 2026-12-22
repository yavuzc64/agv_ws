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

#ifndef AGV_COLLISION_MONITOR__MONITOR_LOGIC_HPP_
#define AGV_COLLISION_MONITOR__MONITOR_LOGIC_HPP_

#include <cstddef>
#include <vector>

#include "agv_nav_core/arc_collision.hpp"
#include "agv_nav_core/types.hpp"
#include "agv_nav_core/velocity_scaler.hpp"

namespace agv_collision_monitor
{

/** Monitor profili; degerler agv_nav_msgs/MonitorState ile aynidir. */
enum class Profile
{
  NAV = 0,
  RECOVERY = 1,
};

/** PLC'nin onayladigi Hokuyo alan modu (agv_nav_msgs/FieldMode ile ayni sira). */
enum class FieldMode
{
  NORMAL = 0,
  WIDE = 1,
  PIVOT = 2,
  FAULT = 3,
};

/** Bir profilin komut ve pay ayarlari (tasarim 5.8). */
struct ProfileParams
{
  bool allow_reverse{false};      /**< false: geri komut sifirlanir. */
  double max_linear_mps{0.0};     /**< Dogrusal hiz tavani [m/s]; 0 = tavan yok. */
  /** Govde cokgeni, base_link'te, disbukey ve saat yonunun tersine sirali. */
  agv_nav_core::Polygon body;
  double margin_front_m{0.0};     /**< On pay [m]. */
  double margin_rear_m{0.0};      /**< Arka pay [m]. */
  double margin_side_m{0.0};      /**< Yan pay [m]. */
};

/** Monitor mantiginin ayarlari (tasarim 5 ve 8). */
struct MonitorParams
{
  double decel_mps2{0.0};                 /**< Varsayilan dogrusal fren ivmesi [m/s^2]. */
  double angular_decel_rad_s2{0.0};       /**< Varsayilan acisal fren ivmesi [rad/s^2]. */
  double actuation_delay_s{0.0};          /**< Islem ve surucu gecikmesi [s]. */
  double assumed_obstacle_speed_mps{0.0}; /**< Engelin robota yaklasma hizi varsayimi [m/s]. */
  std::size_t min_points{1};              /**< Kritik sure icin gereken en az nokta. */
  /** Pay bandindaki noktalar icin gecerli sert pay; kacis hareketleri buna gore denetlenir [m]. */
  double escape_margin_m{0.0};
  /** Pay bandindaki noktaya bundan hizli yaklasan komut durdurulur [m/s]. */
  double escape_approach_tolerance_mps{0.0};
  /** true: yerinde donus hangi profilde olursa olsun recovery govdesi ve paylariyla denetlenir. */
  bool pivot_uses_recovery_body{true};
  /** Komut ve olculen dogrusal hiz bunun altindaysa hareket yerinde donus sayilir [m/s]. */
  double pivot_linear_threshold_mps{0.05};
  /**
   * true: yerinde donus, PLC alani pivot moduna gecene kadar bekletilir; pivot modundayken
   * ilerleme komutu mod donene kadar bekletilir. Mod bilgisi hic gelmediyse kapi acik kalir.
   */
  bool field_gate_enabled{true};
  agv_nav_core::ArcParams arc;            /**< Carpisma suresi ayarlari. */
  agv_nav_core::GovernorParams governor;  /**< Olcek histerezisi. */
  ProfileParams nav;                      /**< Normal surus profili. */
  ProfileParams recovery;                 /**< Kurtarma profili. */
  /** Kurtarmada ilerlerken (yerinde donus degil) en az on pay [m]; 0 = recovery on payi. */
  double recovery_drive_margin_front_m{0.0};
  /** Genis alanda ya da hizliyken nav profilinde en az on pay [m]; 0 = kapali. */
  double fast_margin_front_m{0.0};
  /** Olculen hiz bunun ustundeyse fast_margin_front'un tamami uygulanir [m/s]. */
  double fast_speed_mps{0.0};
  /** On pay bu hizdan fast_speed'e kadar dogrusal buyur [m/s]. */
  double fast_ramp_start_mps{0.0};
};

/** Bir kontrol adiminin girdileri. */
struct MonitorInput
{
  agv_nav_core::Twist2D command;               /**< Istenen hiz. */
  agv_nav_core::Twist2D measured;              /**< Odometriden olculen hiz. */
  std::vector<agv_nav_core::Point2D> points;   /**< Lidar noktalari, base_link'te. */
  double scan_age_s{0.0};                      /**< Taramanin yasi [s]. */
  double dt_s{0.0};                            /**< Kontrol periyodu [s]. */
  bool has_fault{false};                       /**< Tarama ya da TF zaman asimi var mi. */
  Profile profile{Profile::NAV};               /**< Gecerli profil. */
  bool has_field_mode{false};                  /**< Manager'dan alan modu bilgisi geldi mi. */
  FieldMode field_mode{FieldMode::NORMAL};     /**< PLC'nin onayladigi alan modu. */
  double field_linear_cap_mps{0.0};            /**< Moda gore dogrusal hiz tavani [m/s]; 0 = yok. */
  bool is_wide_field{false};                   /**< Genis alan isteniyor ya da hala acik. */
};

/** Bir kontrol adiminin sonucu. */
struct MonitorOutput
{
  agv_nav_core::Twist2D command;   /**< Surucuye gidecek olceklenmis hiz. */
  agv_nav_core::MonitorStatus status{agv_nav_core::MonitorStatus::FAULT};  /**< Durum. */
  double scale{0.0};               /**< Uygulanan olcek. */
  double time_to_collision_s{0.0}; /**< Komut yayinda kritik carpisma suresi [s]. */
  double free_distance_m{0.0};     /**< Komut yayi boyunca serbest mesafe [m]; yoksa NaN. */
  agv_nav_core::Point2D critical_point;  /**< En kritik nokta, base_link'te. */
  bool has_critical_point{false};  /**< critical_point gecerli mi. */
  bool pivot_requested{false};     /**< Komut yerinde donus istiyor (kapidan bagimsiz). */
};

/**
 * Carpisma monitorunun ROS'suz mantigi: profil kisitlari, govde payi, kendi govdesine dusen
 * noktalarin atilmasi, komut ve olculen hiz icin carpisma suresi ve olcek (tasarim 5).
 * Komutun egriligini degistirmez, yalniz buyuklugunu kucultur.
 */
class MonitorLogic
{
public:
  explicit MonitorLogic(const MonitorParams & params);
  MonitorOutput step(const MonitorInput & input);
  const agv_nav_core::Polygon & inflatedFootprint() const;
  void reset();

private:
  /** Pay bandindaki noktalarin degerlendirmesi. */
  struct BandResult
  {
    double max_scale{0.0};           /**< Bant noktalarinin izin verdigi en buyuk olcek. */
    bool is_blocking{false};         /**< Komut bant noktalarina yaklasiyor mu. */
    agv_nav_core::Point2D nearest;   /**< Govdeye en yakin bant noktasi. */
    bool has_nearest{false};         /**< nearest gecerli mi. */
  };

  void splitBandPoints(
    const std::vector<agv_nav_core::Point2D> & points,
    std::vector<agv_nav_core::Point2D> & outside, std::vector<agv_nav_core::Point2D> & band) const;
  BandResult evaluateBandPoints(
    const std::vector<agv_nav_core::Point2D> & band, const ProfileParams & profile,
    const agv_nav_core::Twist2D & command, const agv_nav_core::Twist2D & measured,
    double reaction_time_s) const;
  bool isHeldByFieldMode(
    const MonitorInput & input, const agv_nav_core::Twist2D & command, bool wants_pivot) const;
  void limitToFieldCap(const MonitorInput & input, agv_nav_core::Twist2D & command) const;
  agv_nav_core::Twist2D applyProfile(
    const agv_nav_core::Twist2D & command, const ProfileParams & profile) const;
  agv_nav_core::Polygon buildFootprint(
    const ProfileParams & profile, const agv_nav_core::Twist2D & measured,
    double reaction_time_s) const;
  std::vector<agv_nav_core::Point2D> removeBodyPoints(
    const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Polygon & body) const;

  MonitorParams params_;                    /**< Ayarlar. */
  agv_nav_core::ScaleGovernor governor_;    /**< Olcek histerezisi durumu. */
  agv_nav_core::Polygon inflated_footprint_;  /**< Son adimda kullanilan payli cokgen. */
  ProfileParams recovery_drive_;  /**< Recovery profili, ilerleme on payiyla. */
};

}  // namespace agv_collision_monitor

#endif  // AGV_COLLISION_MONITOR__MONITOR_LOGIC_HPP_
