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

#ifndef AGV_NAV_CORE__SLEW_LIMITER_HPP_
#define AGV_NAV_CORE__SLEW_LIMITER_HPP_

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

Twist2D limitAcceleration(
  const Twist2D & target, const Twist2D & previous, const MotionLimits & limits, double dt_s);
Twist2D saturateWheelSpeeds(const Twist2D & twist, const MotionLimits & limits);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__SLEW_LIMITER_HPP_
