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

#include "agv_nav_core/speed_envelope.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace agv_nav_core
{

namespace
{
constexpr double kMinCurvature_per_m = 1e-9;
}  // namespace

/**
 * Ilerideki tum hiz sinirlarina sabit yavaslamayla uyabilmek icin su an izin verilen
 * en yuksek hizi ve onu belirleyen siniri dondurur; sinir yoksa hiz sonsuzdur.
 */
SpeedDecision computeBrakeEnvelope(
  const std::vector<SpeedConstraint> & constraints, double decel_mps2)
{
  SpeedDecision decision{std::numeric_limits<double>::infinity(), LimitSource::NONE};
  for (const SpeedConstraint & constraint : constraints) {
    // Fren zarfi (tasarim 4.5): s mesafedeki noktaya v_lim hizinda varmak icin
    // v = sqrt(v_lim^2 + 2 a max(s - pay, 0)); hiz profilindeki geri gecisin cevrimici hali.
    const double braking_distance_m = std::max(constraint.distance_m - constraint.margin_m, 0.0);
    const double speed_mps = std::sqrt(
      constraint.limit_mps * constraint.limit_mps + 2.0 * decel_mps2 * braking_distance_m);
    if (speed_mps < decision.speed_mps) {
      decision = {speed_mps, constraint.source};
    }
  }
  return decision;
}

/** Yanal ivme ve acisal hiz sinirlarindan egrilige bagli hiz sinirini dondurur [m/s]. */
double computeCurvatureSpeedLimit(
  double curvature_per_m, double max_lateral_accel_mps2, double max_angular_rad_s)
{
  const double curvature = std::abs(curvature_per_m);
  if (curvature < kMinCurvature_per_m) {
    return std::numeric_limits<double>::infinity();
  }
  // a_yanal = v^2 kappa ve omega = v kappa sinirlarindan (tasarim 4.4.2).
  return std::min(std::sqrt(max_lateral_accel_mps2 / curvature), max_angular_rad_s / curvature);
}

/** Adaylar arasindan en dusuk hizi ve kaynagini dondurur ("en kucugu al" kurali). */
SpeedDecision selectLowestSpeed(const std::vector<SpeedDecision> & candidates)
{
  SpeedDecision lowest{std::numeric_limits<double>::infinity(), LimitSource::NONE};
  for (const SpeedDecision & candidate : candidates) {
    if (candidate.speed_mps < lowest.speed_mps) {
      lowest = candidate;
    }
  }
  return lowest;
}

}  // namespace agv_nav_core
