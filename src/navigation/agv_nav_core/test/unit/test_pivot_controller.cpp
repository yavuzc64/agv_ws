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

#include <algorithm>
#include <cmath>

#include "gtest/gtest.h"

#include "agv_nav_core/pivot_controller.hpp"

using agv_nav_core::PivotParams;

namespace
{
const PivotParams kParams{1.0, 0.15, 2.0, 0.02};
}  // namespace

/** Hiz hatanin isaretini tasir ve azami hizda doyar. */
TEST(PivotController, RateFollowsErrorSignAndSaturates)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computePivotRate(2.0, kParams), 1.0);
  EXPECT_DOUBLE_EQ(agv_nav_core::computePivotRate(-2.0, kParams), -1.0);
}

/** Tolerans disindaki kucuk hatada taban hiz uygulanir. */
TEST(PivotController, MinimumRateOutsideTolerance)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computePivotRate(0.003, kParams), std::sqrt(4.0 * 0.003));
  EXPECT_DOUBLE_EQ(agv_nav_core::computePivotRate(0.004, PivotParams{1.0, 0.15, 2.0, 0.001}), 0.15);
}

/** Ayrik zamanda (20 Hz) farkli baslangic hatalarinda tasma tasarimdaki sinirin altindadir. */
TEST(PivotController, DiscreteOvershootIsSmall)
{
  const double dt_s = 0.05;
  for (const double start_rad : {0.3, 1.0, 2.5, -1.7}) {
    double error_rad = start_rad;
    double rate_rad_s = 0.0;
    double worst_overshoot_rad = 0.0;
    for (int step = 0; step < 400; ++step) {
      const double target_rad_s = agv_nav_core::computePivotRate(error_rad, kParams);
      rate_rad_s += std::clamp(target_rad_s - rate_rad_s, -2.0 * dt_s, 2.0 * dt_s);
      error_rad -= rate_rad_s * dt_s;
      if (error_rad * start_rad < 0.0) {
        worst_overshoot_rad = std::max(worst_overshoot_rad, std::abs(error_rad));
      }
    }
    EXPECT_LT(worst_overshoot_rad, 0.05);
    EXPECT_LT(std::abs(error_rad), 0.05);
  }
}
