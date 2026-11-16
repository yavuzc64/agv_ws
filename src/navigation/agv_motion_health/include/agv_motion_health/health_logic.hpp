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

#ifndef AGV_MOTION_HEALTH__HEALTH_LOGIC_HPP_
#define AGV_MOTION_HEALTH__HEALTH_LOGIC_HPP_

#include <cstdint>

#include "agv_nav_core/cusum.hpp"

namespace agv_motion_health
{

/** Takilma sinifi bitleri; degerler agv_nav_msgs/MotionHealth CLASS_* ile aynidir. */
constexpr uint8_t kClassOk = 0;
constexpr uint8_t kClassStall = 1;
constexpr uint8_t kClassSlipOne = 2;
constexpr uint8_t kClassSlipBoth = 4;
constexpr uint8_t kClassTilt = 8;

/** Bir CUSUM dedektorunun ayar cifti. */
struct CusumParams
{
  double drift{0.0};      /**< nu: normal artik seviyesinin biraz ustu. */
  double threshold{0.0};  /**< h: alarm esigi. */
};

/** Takilma tespitinin ayarlari (tasarim 6.3, 6.6). */
struct HealthParams
{
  CusumParams stall;                 /**< Komut var, teker donmuyor [m/s]. */
  CusumParams yaw;                   /**< Enkoder ve gyro donuste anlasamiyor [rad/s]. */
  CusumParams slip;                  /**< Enkoder ve cevre otelemede anlasamiyor [m/s]. */
  double tilt_threshold_rad{0.0};    /**< Egim alarmi esigi [rad]. */
  double tilt_hold_time_s{0.0};      /**< Egimin esigin ustunde kalmasi gereken sure [s]. */
  double half_track_m{0.0};          /**< Iz genisliginin yarisi; donmeyi teker hizina cevirir [m]. */
  double min_command_mps{0.0};       /**< Bunun altindaki teker hizi komutu sifir sayilir [m/s]. */
  double ramp_time_s{0.0};           /**< Komut basladiktan sonra birikimin sifir tutuldugu sure [s]. */
};

/** Bir adimin girdileri. */
struct HealthInput
{
  double commanded_linear_mps{0.0};      /**< Son komut, dogrusal. */
  double commanded_angular_rad_s{0.0};   /**< Son komut, acisal. */
  double encoder_linear_mps{0.0};        /**< Ham teker odometrisi, dogrusal. */
  double encoder_angular_rad_s{0.0};     /**< Ham teker odometrisi, acisal. */
  double gyro_angular_rad_s{0.0};        /**< IMU yaw hizi, base_link. */
  double reference_linear_mps{0.0};      /**< Enkoderden bagimsiz oteleme hizi. */
  bool is_reference_valid{false};        /**< reference_linear_mps gecerli mi. */
  double tilt_rad{0.0};                  /**< Duz zemin referansina gore egim [rad]. */
  double dt_s{0.0};                      /**< Adim suresi [s]. */
};

/** Bir adimin sonucu. */
struct HealthOutput
{
  uint8_t classification{kClassOk};  /**< Sinif bit maskesi. */
  double stall_residual{0.0};        /**< r_stall [m/s]. */
  double yaw_residual{0.0};          /**< r_yaw [rad/s]. */
  double slip_residual{0.0};         /**< r_slip [m/s]. */
  double stall_sum{0.0};             /**< g_stall. */
  double yaw_sum{0.0};               /**< g_yaw. */
  double slip_sum{0.0};              /**< g_slip. */
};

/**
 * Hareket tutarliligi denetimi: komut, enkoder, gyro ve cevre normalde ayni hareketi anlatir;
 * aralarindaki fark buyuyup kalici olursa takilma ya da patinaj vardir (tasarim 6.3).
 */
class HealthLogic
{
public:
  explicit HealthLogic(const HealthParams & params);
  HealthOutput step(const HealthInput & input);

private:
  bool updateTiltAlarm(double tilt_rad, double dt_s);

  HealthParams params_;          /**< Ayarlar. */
  agv_nav_core::Cusum stall_;    /**< Komut - enkoder dedektoru. */
  agv_nav_core::Cusum yaw_;      /**< Enkoder - gyro dedektoru. */
  agv_nav_core::Cusum slip_;     /**< Enkoder - cevre dedektoru. */
  double command_elapsed_s_{0.0};  /**< Komutun sifirdan farkli oldugu sure [s]. */
  double tilt_elapsed_s_{0.0};     /**< Egimin esigin ustunde kaldigi sure [s]. */
};

}  // namespace agv_motion_health

#endif  // AGV_MOTION_HEALTH__HEALTH_LOGIC_HPP_
