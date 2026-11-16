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

#include "gtest/gtest.h"

#include "agv_nav_core/velocity_scaler.hpp"

using agv_nav_core::GovernorParams;
using agv_nav_core::MonitorStatus;
using agv_nav_core::ScaleGovernor;
using agv_nav_core::Twist2D;

/** Duz gidiste olcek bilinen fren mesafesi formulune iner: v T + v^2 / (2 a) = d. */
TEST(VelocityScaler, StraightMotionMatchesBrakingDistance)
{
  const Twist2D twist{1.0, 0.0};
  const double scale = agv_nav_core::computeMaxScale(0.5, twist, 1.0, 2.0, 0.2);
  const double speed_mps = scale * twist.linear_mps;
  EXPECT_NEAR(speed_mps * 0.2 + speed_mps * speed_mps / 2.0, 0.5, 1e-9);
}

/** Azami olcekle baslayip gecikme ve frenle duran robot carpisma suresini asmaz. */
TEST(VelocityScaler, BrakingSimulationStaysWithinCollisionTime)
{
  const Twist2D twist{0.6, 0.8};
  const double sigma_s = 1.2;
  const double reaction_s = 0.15;
  const double scale = agv_nav_core::computeMaxScale(sigma_s, twist, 0.8, 1.5, reaction_s);
  const double beta = std::min(0.8 / 0.6, 1.5 / 0.8);
  const double dt_s = 1e-4;
  double progress_s = scale * reaction_s;
  for (double k = scale; k > 0.0; k -= beta * dt_s) {
    progress_s += k * dt_s;
  }
  EXPECT_NEAR(progress_s, sigma_s, 5e-3);
}

/** Engel ya da hareket yoksa olcek sinirlanmaz. */
TEST(VelocityScaler, NoObstacleOrNoMotionIsUnlimited)
{
  EXPECT_TRUE(std::isinf(agv_nav_core::computeMaxScale(INFINITY, {1.0, 0.0}, 1.0, 1.0, 0.1)));
  EXPECT_TRUE(std::isinf(agv_nav_core::computeMaxScale(1.0, {0.0, 0.0}, 1.0, 1.0, 0.1)));
}

/** Carpisma suresi sifirken olcek sifirdir. */
TEST(VelocityScaler, ZeroTimeGivesZeroScale)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computeMaxScale(0.0, {1.0, 0.0}, 1.0, 1.0, 0.1), 0.0);
}

/** Yonetici kapali baslar; temiz sure dolunca olcek sinirli hizla artar. */
TEST(ScaleGovernor, StartsStoppedAndRisesSmoothly)
{
  ScaleGovernor governor(GovernorParams{0.05, 0.25, 0.5, 1.0});
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(governor.update(INFINITY, 0.1, false).status, MonitorStatus::STOPPED);
  }
  const auto first = governor.update(INFINITY, 0.1, false);
  EXPECT_EQ(first.status, MonitorStatus::LIMITING);
  EXPECT_NEAR(first.scale, 0.1, 1e-12);
  agv_nav_core::GovernorOutput output;
  for (int i = 0; i < 10; ++i) {
    output = governor.update(INFINITY, 0.1, false);
  }
  EXPECT_EQ(output.status, MonitorStatus::NOMINAL);
  EXPECT_DOUBLE_EQ(output.scale, 1.0);
}

/** Olcek azalisi aninda uygulanir; esigin altinda durulur ve histerezisle cikilir. */
TEST(ScaleGovernor, DropsImmediatelyAndResumesWithHysteresis)
{
  ScaleGovernor governor(GovernorParams{0.05, 0.25, 0.3, 10.0});
  for (int i = 0; i < 10; ++i) {
    governor.update(INFINITY, 0.1, false);
  }
  EXPECT_DOUBLE_EQ(governor.update(0.4, 0.1, false).scale, 0.4);
  EXPECT_EQ(governor.update(0.03, 0.1, false).status, MonitorStatus::STOPPED);
  EXPECT_EQ(governor.update(0.2, 0.1, false).status, MonitorStatus::STOPPED);
  EXPECT_EQ(governor.update(0.5, 0.1, false).status, MonitorStatus::STOPPED);
  EXPECT_EQ(governor.update(0.1, 0.1, false).status, MonitorStatus::STOPPED);
  governor.update(0.5, 0.1, false);
  governor.update(0.5, 0.1, false);
  EXPECT_EQ(governor.update(0.5, 0.1, false).status, MonitorStatus::LIMITING);
}

/** Ariza cikisi sifirlar ve durma kilidini kapatir. */
TEST(ScaleGovernor, FaultForcesZeroAndRelatches)
{
  ScaleGovernor governor(GovernorParams{0.05, 0.25, 0.2, 10.0});
  for (int i = 0; i < 10; ++i) {
    governor.update(INFINITY, 0.1, false);
  }
  const auto fault = governor.update(INFINITY, 0.1, true);
  EXPECT_EQ(fault.status, MonitorStatus::FAULT);
  EXPECT_DOUBLE_EQ(fault.scale, 0.0);
  EXPECT_EQ(governor.update(INFINITY, 0.1, false).status, MonitorStatus::STOPPED);
}
