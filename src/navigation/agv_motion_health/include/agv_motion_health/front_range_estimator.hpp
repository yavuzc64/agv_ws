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

#ifndef AGV_MOTION_HEALTH__FRONT_RANGE_ESTIMATOR_HPP_
#define AGV_MOTION_HEALTH__FRONT_RANGE_ESTIMATOR_HPP_

#include <vector>

namespace agv_motion_health
{

/** On sektor hiz kestiriminin ayarlari. */
struct FrontRangeParams
{
  double sector_rad{0.0};        /**< On sektorun toplam acisi [rad]. */
  double max_range_m{0.0};       /**< Medyan menzil bundan uzaksa kestirim gecersiz [m]. */
  double max_speed_mps{0.0};     /**< Bundan buyuk kestirim gecersiz (sektore giren/cikan cisim). */
  double filter_time_s{0.0};     /**< Alcak geciren filtre zaman sabiti [s]. */
  int min_beams{0};              /**< Sektorde gereken en az gecerli isin. */
};

/**
 * Enkoderden bagimsiz oteleme hizi: robotun onundeki dar sektorde medyan lidar menzilinin
 * zamana gore degisimi (tasarim 6.3, secenek 1). Duvara ya da kabine dogru giderken iyi calisir;
 * acik alanda ve donerken gecersizdir, bu yuzden gecerlilik bayragiyla kullanilir.
 */
class FrontRangeEstimator
{
public:
  explicit FrontRangeEstimator(const FrontRangeParams & params);
  void update(
    const std::vector<float> & ranges_m, double angle_min_rad, double angle_increment_rad,
    double stamp_s);
  double speed() const;
  bool isValid() const;
  void invalidate();

private:
  FrontRangeParams params_;          /**< Ayarlar. */
  double previous_range_m_{0.0};     /**< Onceki medyan menzil [m]. */
  double previous_stamp_s_{0.0};     /**< Onceki taramanin zamani [s]. */
  double speed_mps_{0.0};            /**< Filtrelenmis yaklasma hizi [m/s]. */
  bool has_previous_{false};         /**< Onceki olcum var mi. */
  bool is_valid_{false};             /**< Kestirim gecerli mi. */
};

}  // namespace agv_motion_health

#endif  // AGV_MOTION_HEALTH__FRONT_RANGE_ESTIMATOR_HPP_
