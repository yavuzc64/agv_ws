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

#include "agv_nav_core/pivot_controller.hpp"

#include <algorithm>
#include <cmath>

namespace agv_nav_core
{

/** Yon hatasindan yerinde donus hizini dondurur [rad/s]; isareti hatanin isaretidir. */
double computePivotRate(double heading_error_rad, const PivotParams & params)
{
  const double error_rad = std::abs(heading_error_rad);
  // Karekok profili (tasarim 4.6): sabit alpha ile tam hedefte durmanin hiz siniri
  // omega = sqrt(2 alpha |e|), zaman-optimal profilin frenleme koludur.
  double rate_rad_s =
    std::min(params.max_rate_rad_s, std::sqrt(2.0 * params.decel_rad_s2 * error_rad));
  if (error_rad > params.tolerance_rad && rate_rad_s < params.min_rate_rad_s) {
    rate_rad_s = params.min_rate_rad_s;
  }
  return std::copysign(rate_rad_s, heading_error_rad);
}

}  // namespace agv_nav_core
