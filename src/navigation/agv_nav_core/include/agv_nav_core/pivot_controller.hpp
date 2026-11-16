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

#ifndef AGV_NAV_CORE__PIVOT_CONTROLLER_HPP_
#define AGV_NAV_CORE__PIVOT_CONTROLLER_HPP_

namespace agv_nav_core
{

/** Yerinde donus kanununun ayarlari (tasarim 4.6). */
struct PivotParams
{
  double max_rate_rad_s{0.0};   /**< Azami pivot hizi [rad/s]. */
  double min_rate_rad_s{0.0};   /**< Surtunmeyi yenen taban hiz [rad/s]. */
  double decel_rad_s2{0.0};     /**< Hedefte durmak icin varsayilan yavaslama [rad/s^2]. */
  double tolerance_rad{0.0};    /**< Bu hatanin altinda taban hiz uygulanmaz [rad]. */
};

double computePivotRate(double heading_error_rad, const PivotParams & params);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__PIVOT_CONTROLLER_HPP_
