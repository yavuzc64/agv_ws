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

#include "gtest/gtest.h"

#include "agv_nav_core/slew_limiter.hpp"

using agv_nav_core::MotionLimits;
using agv_nav_core::Twist2D;

namespace
{
const MotionLimits kLimits{0.5, 1.0, 2.0, 0.518, 0.6};
}  // namespace

/** Hizlanma ve yavaslama ayri sinirlarla kirpilir. */
TEST(SlewLimiter, AccelAndDecelUseSeparateLimits)
{
  const Twist2D faster = agv_nav_core::limitAcceleration({1.0, 0.0}, {0.2, 0.0}, kLimits, 0.1);
  EXPECT_NEAR(faster.linear_mps, 0.25, 1e-12);
  const Twist2D slower = agv_nav_core::limitAcceleration({0.0, 0.0}, {0.5, 0.0}, kLimits, 0.1);
  EXPECT_NEAR(slower.linear_mps, 0.4, 1e-12);
}

/** Geri hizlanma da hizlanma sinirini kullanir. */
TEST(SlewLimiter, ReverseSpeedUpUsesAccelLimit)
{
  const Twist2D result = agv_nav_core::limitAcceleration({-1.0, 0.0}, {-0.2, 0.0}, kLimits, 0.1);
  EXPECT_NEAR(result.linear_mps, -0.25, 1e-12);
}

/** Acisal hiz adimi acisal ivme siniriyla kirpilir. */
TEST(SlewLimiter, AngularStepIsLimited)
{
  const Twist2D result = agv_nav_core::limitAcceleration({0.0, 1.0}, {0.0, 0.0}, kLimits, 0.05);
  EXPECT_NEAR(result.angular_rad_s, 0.1, 1e-12);
}

/** Teker doygunlugunda egrilik (omega / v) korunur. */
TEST(SlewLimiter, SaturationKeepsCurvature)
{
  const Twist2D command{1.0, 2.0};
  const Twist2D result = agv_nav_core::saturateWheelSpeeds(command, kLimits);
  EXPECT_NEAR(result.angular_rad_s / result.linear_mps, 2.0, 1e-12);
  EXPECT_NEAR(result.linear_mps + result.angular_rad_s * 0.518 / 2.0, 0.6, 1e-12);
}

/** Sinirin altindaki komut degismez. */
TEST(SlewLimiter, CommandBelowLimitIsUnchanged)
{
  const Twist2D result = agv_nav_core::saturateWheelSpeeds({0.2, 0.3}, kLimits);
  EXPECT_DOUBLE_EQ(result.linear_mps, 0.2);
  EXPECT_DOUBLE_EQ(result.angular_rad_s, 0.3);
}
