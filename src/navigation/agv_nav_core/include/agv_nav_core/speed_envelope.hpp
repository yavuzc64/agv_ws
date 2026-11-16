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

#ifndef AGV_NAV_CORE__SPEED_ENVELOPE_HPP_
#define AGV_NAV_CORE__SPEED_ENVELOPE_HPP_

#include <vector>

namespace agv_nav_core
{

/** Hizi o an hangi sinirin belirledigi; degerler agv_nav_msgs/PlannerDebug ile aynidir. */
enum class LimitSource
{
  NONE = 0,
  MAX_SPEED = 1,
  CURVATURE = 2,
  BRAKE_ENVELOPE = 3,
  SPEED_ZONE = 4,
  GOAL = 5,
  COST = 6,
  ACCEL = 7,
};

/** Yol uzerinde ileride uyulmasi gereken bir hiz siniri. */
struct SpeedConstraint
{
  double distance_m{0.0};  /**< Robottan sinir noktasina yol mesafesi [m]. */
  double limit_mps{0.0};   /**< O noktada izin verilen hiz [m/s]. */
  double margin_m{0.0};    /**< Sinir noktasindan once birakilan pay [m]. */
  LimitSource source{LimitSource::BRAKE_ENVELOPE};  /**< Sinirin kaynagi. */
};

/** Secilen hiz ve onu belirleyen sinir. */
struct SpeedDecision
{
  double speed_mps{0.0};                   /**< Izin verilen hiz [m/s]. */
  LimitSource source{LimitSource::NONE};   /**< Hizi belirleyen sinir. */
};

SpeedDecision computeBrakeEnvelope(
  const std::vector<SpeedConstraint> & constraints, double decel_mps2);
double computeCurvatureSpeedLimit(
  double curvature_per_m, double max_lateral_accel_mps2, double max_angular_rad_s);
SpeedDecision selectLowestSpeed(const std::vector<SpeedDecision> & candidates);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__SPEED_ENVELOPE_HPP_
