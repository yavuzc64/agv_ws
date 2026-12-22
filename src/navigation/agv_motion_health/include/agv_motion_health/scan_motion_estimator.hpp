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

#ifndef AGV_MOTION_HEALTH__SCAN_MOTION_ESTIMATOR_HPP_
#define AGV_MOTION_HEALTH__SCAN_MOTION_ESTIMATOR_HPP_

#include <deque>
#include <vector>

#include "agv_nav_core/scan_shift.hpp"
#include "agv_nav_core/types.hpp"

namespace agv_motion_health
{

/** Tarama karsilastirmali hareket denetiminin ayarlari. */
struct ScanMotionParams
{
  double window_s{0.0};      /**< Karsilastirilan iki tarama arasindaki en kisa sure [s]. */
  double min_travel_m{0.0};  /**< Pencerede teker yolu bundan kisaysa karar verilmez [m]. */
  double min_contrast_m{0.0};  /**< Verinin hareketleri ayirt ettigini gosteren en az fark [m]. */
  double max_error_m{0.0};   /**< En iyi kaymada bile hata bundan buyukse sahne degismistir [m]. */
  double min_range_m{0.0};   /**< Lidara bundan yakin noktalar (kendi parcalari) atilir [m]. */
  double max_range_m{0.0};   /**< Bundan uzak noktalar atilir [m]. */
  int min_points{0};         /**< Karsilastirma icin gereken en az eslesen nokta. */
  /** Ayirt edicilik en iyinin bu kadar cevresinde olculur [m]; 0 = teker ve sifir kaymayla. */
  double probe_m{0.0};
};

/**
 * Enkoderden bagimsiz oteleme denetimi: window kadar onceki taramaya gore robotun ileri yonde ne
 * kadar kaydigini tum tarama uzerinden arar (donme jiroskoptan verilir). Teker yolu ile bulunan
 * kayma arasindaki fark patinajdir. Sahne kaymayi ayirt edemiyorsa (ornek: iki duz duvarli uzun
 * koridor) sonuc gecersizdir.
 */
class ScanMotionEstimator
{
public:
  explicit ScanMotionEstimator(const ScanMotionParams & params);
  void update(
    const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Point2D & lidar,
    double stamp_s, double travel_m, double yaw_rad);
  bool isValid() const;
  double slipSpeed() const;
  void invalidate();

private:
  /** Gecmiste tutulan bir tarama. */
  struct Frame
  {
    agv_nav_core::RangeProfile profile;  /**< Lidar cevresinde aci kutularina dizilmis menziller. */
    double stamp_s{0.0};           /**< Tarama ani [s]. */
    double travel_m{0.0};          /**< O ana kadarki teker yolu [m]. */
    double yaw_rad{0.0};           /**< O anki jiroskop acisi [rad]. */
  };

  agv_nav_core::ScanShiftParams shiftParams() const;
  bool computeError(
    const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Point2D & lidar,
    const Frame & reference, double shift_m, double turn_rad, double & error_m) const;
  void compareEnds(
    const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Point2D & lidar,
    const Frame & reference, double stamp_s, double wheel_m, double turn_rad);
  void compareNeighbours(
    const std::vector<agv_nav_core::Point2D> & points, const agv_nav_core::Point2D & lidar,
    const Frame & reference, double stamp_s, double wheel_m, double turn_rad);

  ScanMotionParams params_;     /**< Ayarlar. */
  std::deque<Frame> history_;   /**< Son pencere kadar tarama. */
  double slip_mps_{0.0};        /**< Teker hizinin gercek hizi asan kismi [m/s]. */
  bool is_valid_{false};        /**< slip_mps_ gecerli mi. */
};

}  // namespace agv_motion_health

#endif  // AGV_MOTION_HEALTH__SCAN_MOTION_ESTIMATOR_HPP_
