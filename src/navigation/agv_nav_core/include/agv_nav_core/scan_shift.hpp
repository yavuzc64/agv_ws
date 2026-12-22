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

#ifndef AGV_NAV_CORE__SCAN_SHIFT_HPP_
#define AGV_NAV_CORE__SCAN_SHIFT_HPP_

#include <optional>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Iki taramanin karsilastirilmasinda kullanilan esikler. */
struct ScanShiftParams
{
  double min_range_m{0.4};       /**< Lidara bundan yakin noktalar (kendi parcalari) atilir [m]. */
  double max_range_m{10.0};      /**< Bundan uzak noktalar atilir [m]. */
  double min_contrast_m{0.008};  /**< Verinin hareketleri ayirt ettigini gosteren en az fark [m]. */
  double max_error_m{0.08};      /**< En iyi kaymada bile hata bundan buyukse sahne degismistir. */
  int min_points{40};            /**< Karsilastirma icin gereken en az eslesen nokta. */
};

/** Lidar cevresinde aci kutularina dizilmis tarama; bos kutu 0. */
struct RangeProfile
{
  std::vector<double> ranges_m;  /**< Aci kutusu basina en yakin menzil [m]. */
};

/** Iki tarama arasindaki otelemeyi arama alani. */
struct ScanShiftSearch
{
  double range_x_m{0.8};  /**< Ileri ve geri aranan en buyuk oteleme [m]. */
  double range_y_m{0.2};  /**< Yanlara aranan en buyuk oteleme [m]. */
  double step_m{0.02};    /**< Arama adimi [m]. */
  /** Ileri yonde ayirt edicilik denetiminin uzakligi; en buyuk artiklar atildigi icin kisa
   * uzaklikta fark kaybolur [m]. */
  double probe_m{0.2};
};

/** Referans taramadaki robot cercevesinde oteleme. */
struct ScanShift
{
  double x_m{0.0};  /**< Ileri [m]. */
  double y_m{0.0};  /**< Sola [m]. */
};

RangeProfile buildRangeProfile(
  const std::vector<Point2D> & points, const Point2D & lidar, const ScanShiftParams & params);
std::optional<double> computeShiftError(
  const std::vector<Point2D> & points, const Point2D & lidar, const RangeProfile & reference,
  const ScanShift & shift, double turn_rad, const ScanShiftParams & params);
std::optional<ScanShift> estimateScanShift(
  const std::vector<Point2D> & points, const Point2D & lidar, const RangeProfile & reference,
  double turn_rad, const ScanShiftSearch & search, const ScanShiftParams & params);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__SCAN_SHIFT_HPP_
