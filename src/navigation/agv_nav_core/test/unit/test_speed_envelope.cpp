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

#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/speed_envelope.hpp"

using agv_nav_core::LimitSource;
using agv_nav_core::SpeedConstraint;
using agv_nav_core::SpeedDecision;

/** Zarfi izleyen robot yavas bolge sinirina sinir hizini asmadan varir. */
TEST(SpeedEnvelope, SlowZoneIsReachedAtItsLimit)
{
  const double decel_mps2 = 0.5;
  const double dt_s = 0.01;
  double distance_m = 2.0;
  double speed_mps = 1.0;
  while (distance_m > 0.0) {
    const SpeedDecision envelope = agv_nav_core::computeBrakeEnvelope(
      {{distance_m, 0.3, 0.0, LimitSource::SPEED_ZONE}}, decel_mps2);
    speed_mps = std::min(speed_mps, envelope.speed_mps);
    distance_m -= speed_mps * dt_s;
  }
  EXPECT_LE(speed_mps, 0.3 + 0.01);
  EXPECT_GE(speed_mps, 0.3 - 0.01);
}

/** Pay, hizin sinir noktasindan once dusmesini saglar. */
TEST(SpeedEnvelope, MarginStopsBeforeTheConstraint)
{
  const SpeedDecision decision = agv_nav_core::computeBrakeEnvelope(
    {{0.08, 0.0, 0.10, LimitSource::GOAL}}, 1.0);
  EXPECT_DOUBLE_EQ(decision.speed_mps, 0.0);
  EXPECT_EQ(decision.source, LimitSource::GOAL);
}

/** En kisitlayici sinir secilir ve kaynagi bildirilir. */
TEST(SpeedEnvelope, TightestConstraintWins)
{
  const SpeedDecision decision = agv_nav_core::computeBrakeEnvelope(
    {{5.0, 0.0, 0.0, LimitSource::GOAL}, {0.5, 0.2, 0.0, LimitSource::SPEED_ZONE}}, 0.5);
  EXPECT_EQ(decision.source, LimitSource::SPEED_ZONE);
  EXPECT_NEAR(decision.speed_mps, std::sqrt(0.04 + 0.5), 1e-12);
}

/** Sinir yokken zarf hizi kisitlamaz. */
TEST(SpeedEnvelope, NoConstraintMeansNoLimit)
{
  EXPECT_TRUE(std::isinf(agv_nav_core::computeBrakeEnvelope({}, 0.5).speed_mps));
}

/** Egrilik siniri yanal ivme ve acisal hizdan kucuk olani verir. */
TEST(SpeedEnvelope, CurvatureLimitUsesBothBounds)
{
  EXPECT_TRUE(std::isinf(agv_nav_core::computeCurvatureSpeedLimit(0.0, 0.5, 1.0)));
  EXPECT_NEAR(agv_nav_core::computeCurvatureSpeedLimit(2.0, 0.5, 10.0), 0.5, 1e-12);
  EXPECT_NEAR(agv_nav_core::computeCurvatureSpeedLimit(-2.0, 50.0, 1.0), 0.5, 1e-12);
}

/** En kucugu al kurali kaynagi korur. */
TEST(SpeedEnvelope, SelectLowestKeepsSource)
{
  const SpeedDecision lowest = agv_nav_core::selectLowestSpeed(
    {{0.8, LimitSource::MAX_SPEED}, {0.4, LimitSource::CURVATURE}});
  EXPECT_EQ(lowest.source, LimitSource::CURVATURE);
  EXPECT_DOUBLE_EQ(lowest.speed_mps, 0.4);
}
