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

#include "agv_nav_core/breadcrumb.hpp"

using agv_nav_core::Breadcrumb;
using agv_nav_core::Pose2D;

/** Ters iz yeniden eskiye siralanir ve istenen mesafeyi asmaz. */
TEST(Breadcrumb, ReversedTrailIsNewestFirstAndBounded)
{
  Breadcrumb trail(10.0, 0.04);
  for (int i = 0; i <= 40; ++i) {
    trail.add({i * 0.05, 0.0, 0.0});
  }
  const std::vector<Pose2D> reversed = trail.buildReversedTrail(0.5);
  ASSERT_GE(reversed.size(), 2u);
  EXPECT_NEAR(reversed.front().x_m, 2.0, 1e-9);
  for (std::size_t i = 1; i < reversed.size(); ++i) {
    EXPECT_LT(reversed[i].x_m, reversed[i - 1].x_m);
  }
  EXPECT_LE(reversed.front().x_m - reversed.back().x_m, 0.5 + 1e-9);
}

/** Iz uzunlugu siniri asinca en eski kayitlar atilir. */
TEST(Breadcrumb, KeepsOnlyMaxLength)
{
  Breadcrumb trail(1.0, 0.04);
  for (int i = 0; i <= 100; ++i) {
    trail.add({i * 0.05, 0.0, 0.0});
  }
  EXPECT_LE(trail.length(), 1.0 + 1e-9);
  const std::vector<Pose2D> reversed = trail.buildReversedTrail(100.0);
  EXPECT_GE(reversed.back().x_m, 5.0 - 1.0 - 1e-9);
}

/** Kayit araligindan kisa adimlar eklenmez; durmus robot izi sisirmez. */
TEST(Breadcrumb, IgnoresStepsShorterThanSpacing)
{
  Breadcrumb trail(10.0, 0.05);
  for (int i = 0; i < 100; ++i) {
    trail.add({0.001 * (i % 3), 0.0, 0.0});
  }
  EXPECT_DOUBLE_EQ(trail.length(), 0.0);
  EXPECT_EQ(trail.buildReversedTrail(1.0).size(), 1u);
}
