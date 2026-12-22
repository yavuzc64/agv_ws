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

#include "agv_nav_core/velocity_scaler.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace agv_nav_core
{

namespace
{
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kMinSpeed = 1e-6;
}  // namespace

/**
 * Carpisma suresinden, robotun engelden once durabildigi en buyuk komut olcegini dondurur.
 * Sonuc 1'den buyuk olabilir (sinirlama gerekmez); engel ya da hareket yoksa sonsuzdur.
 */
double computeMaxScale(
  double time_to_collision_s, const Twist2D & twist, double decel_mps2,
  double angular_decel_rad_s2, double reaction_time_s)
{
  const double linear_mps = std::abs(twist.linear_mps);
  const double angular_rad_s = std::abs(twist.angular_rad_s);
  if (!std::isfinite(time_to_collision_s) ||
    (linear_mps < kMinSpeed && angular_rad_s < kMinSpeed))
  {
    return kInfinity;
  }
  // Komut k ile olceklenince robot ayni yayda kalir; k'nin azalma hizi hem dogrusal hem
  // acisal yavaslama sinirina uymalidir: beta = min(a / |v|, alpha / |w|) (tasarim 5.4).
  const double linear_rate = linear_mps < kMinSpeed ? kInfinity : decel_mps2 / linear_mps;
  const double angular_rate =
    angular_rad_s < kMinSpeed ? kInfinity : angular_decel_rad_s2 / angular_rad_s;
  const double beta = std::min(linear_rate, angular_rate);
  // Gecikme T_r boyunca hiz sabit kalir, sonra beta ile sifira iner; durana kadar yay
  // uzerinde kat edilen nominal sure k T_r + k^2 / (2 beta) <= sigma olmalidir. Pozitif kok:
  // k = -beta T_r + sqrt((beta T_r)^2 + 2 beta sigma).
  const double delay_term = beta * reaction_time_s;
  return -delay_term + std::sqrt(delay_term * delay_term + 2.0 * beta * time_to_collision_s);
}

/** Yoneticiyi verilen ayarlarla kurar; durma kilidi kapali baslar. */
ScaleGovernor::ScaleGovernor(const GovernorParams & params)
: params_(params)
{
}

/** Durma kilidini kapatir ve olcegi sifirlar. */
void ScaleGovernor::reset()
{
  scale_ = 0.0;
  clear_elapsed_s_ = 0.0;
  is_stopped_ = true;
}

/**
 * Izin verilen azami olcekten bu adimda uygulanacak olcegi ve durumu cikarir. Ariza ve
 * durma sifir cikis verir; durmadan cikmak icin resume_scale clear_time boyunca kesintisiz
 * saglanmalidir, boylece engel cekilir cekilmez sarsintili kalkis olmaz.
 */
GovernorOutput ScaleGovernor::update(double max_scale, double dt_s, bool has_fault)
{
  if (has_fault) {
    reset();
    return {MonitorStatus::FAULT, 0.0};
  }
  if (!is_stopped_ && max_scale <= params_.stop_scale) {
    reset();
  }
  if (is_stopped_) {
    const bool is_clear = max_scale > params_.resume_scale;
    clear_elapsed_s_ = is_clear ? clear_elapsed_s_ + dt_s : 0.0;
    if (!is_clear || clear_elapsed_s_ < params_.clear_time_s) {
      return {MonitorStatus::STOPPED, 0.0};
    }
    is_stopped_ = false;
  }
  const double target = std::min(1.0, max_scale);
  scale_ = target < scale_ ? target : std::min(target, scale_ + params_.rise_rate_per_s * dt_s);
  const bool is_nominal = scale_ >= 1.0 && max_scale >= 1.0;
  return {is_nominal ? MonitorStatus::NOMINAL : MonitorStatus::LIMITING, scale_};
}

}  // namespace agv_nav_core
