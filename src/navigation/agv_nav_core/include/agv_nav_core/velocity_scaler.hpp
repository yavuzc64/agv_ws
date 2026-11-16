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

#ifndef AGV_NAV_CORE__VELOCITY_SCALER_HPP_
#define AGV_NAV_CORE__VELOCITY_SCALER_HPP_

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Monitor durumlari; degerler agv_nav_msgs/MonitorState ile aynidir. */
enum class MonitorStatus
{
  NOMINAL = 0,
  LIMITING = 1,
  STOPPED = 2,
  FAULT = 3,
};

/** Olcek histerezisinin ayarlari (tasarim 5.7). */
struct GovernorParams
{
  double stop_scale{0.05};      /**< Olcek bunun altina inerse durulur. */
  double resume_scale{0.25};    /**< Yeniden kalkis icin gereken olcek. */
  double clear_time_s{1.0};     /**< resume_scale'in kesintisiz saglanmasi gereken sure [s]. */
  double rise_rate_per_s{1.0};  /**< Olcegin en hizli artisi [1/s]. */
};

/** Bir adimda uygulanacak olcek ve durum. */
struct GovernorOutput
{
  MonitorStatus status{MonitorStatus::NOMINAL};  /**< Durum. */
  double scale{1.0};                             /**< Komuta uygulanacak olcek, 0 ile 1 arasi. */
};

/**
 * Izin verilen azami olcekten uygulanacak olcegi cikarir: azalis aninda, artis sinirli,
 * durmadan cikis histerezisli (tasarim 5.7).
 */
class ScaleGovernor
{
public:
  explicit ScaleGovernor(const GovernorParams & params);
  GovernorOutput update(double max_scale, double dt_s, bool has_fault);
  void reset();

private:
  GovernorParams params_;       /**< Ayarlar. */
  double scale_{0.0};           /**< Son uygulanan olcek. */
  double clear_elapsed_s_{0.0}; /**< resume_scale'in ustunde gecen sure [s]. */
  bool is_stopped_{true};       /**< Durma kilidi; acilista kapali baslar. */
};

double computeMaxScale(
  double time_to_collision_s, const Twist2D & twist, double decel_mps2,
  double angular_decel_rad_s2, double reaction_time_s);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__VELOCITY_SCALER_HPP_
