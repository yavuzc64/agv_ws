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

#include "agv_motion_health/front_range_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace agv_motion_health
{

/** Kestiriciyi verilen ayarlarla kurar. */
FrontRangeEstimator::FrontRangeEstimator(const FrontRangeParams & params)
: params_(params)
{
}

/**
 * Yeni taramadan on sektor medyan menzilini bulur ve yaklasma hizini gunceller. Lidar yaw'i
 * sifir oldugundan tarama acisi 0 robotun onudur; ters montaj (roll = pi) sektoru degistirmez.
 */
void FrontRangeEstimator::update(
  const std::vector<float> & ranges_m, double angle_min_rad, double angle_increment_rad,
  double stamp_s)
{
  std::vector<float> sector;
  for (std::size_t i = 0; i < ranges_m.size(); ++i) {
    const double angle_rad = angle_min_rad + i * angle_increment_rad;
    if (std::abs(angle_rad) <= params_.sector_rad / 2.0 && std::isfinite(ranges_m[i]) &&
      ranges_m[i] > 0.0F)
    {
      sector.push_back(ranges_m[i]);
    }
  }
  if (static_cast<int>(sector.size()) < params_.min_beams) {
    invalidate();
    return;
  }
  std::nth_element(sector.begin(), sector.begin() + sector.size() / 2, sector.end());
  const double range_m = sector[sector.size() / 2];
  const double dt_s = stamp_s - previous_stamp_s_;
  const bool can_differentiate = has_previous_ && dt_s > 0.0;
  // Robot ileri giderken ondeki sabit yuzeyin menzili azalir: v_ref = -d(menzil) / dt.
  const double raw_speed_mps = can_differentiate ? -(range_m - previous_range_m_) / dt_s : 0.0;
  previous_range_m_ = range_m;
  previous_stamp_s_ = stamp_s;
  has_previous_ = true;
  if (!can_differentiate || range_m > params_.max_range_m ||
    std::abs(raw_speed_mps) > params_.max_speed_mps)
  {
    is_valid_ = false;
    return;
  }
  // Birinci derece alcak geciren filtre: menzil turevi gurultuludur.
  const double blend = dt_s / (params_.filter_time_s + dt_s);
  speed_mps_ = is_valid_ ? speed_mps_ + blend * (raw_speed_mps - speed_mps_) : raw_speed_mps;
  is_valid_ = true;
}

/** Filtrelenmis yaklasma hizini dondurur [m/s]. */
double FrontRangeEstimator::speed() const
{
  return speed_mps_;
}

/** Kestirim gecerli mi. */
bool FrontRangeEstimator::isValid() const
{
  return is_valid_;
}

/** Kestirimi gecersiz kilar (tarama yok ya da robot donuyor). */
void FrontRangeEstimator::invalidate()
{
  is_valid_ = false;
  has_previous_ = false;
}

}  // namespace agv_motion_health
