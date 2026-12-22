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

#include "agv_nav_core/pure_pursuit.hpp"

using agv_nav_core::PathSample;
using agv_nav_core::Point2D;

/** Lookahead mesafesi hizla buyur ve iki uctan kirpilir. */
TEST(PurePursuit, LookaheadDistanceIsClamped)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computeLookaheadDistance(0.0, 1.2, 0.35, 1.2), 0.35);
  EXPECT_DOUBLE_EQ(agv_nav_core::computeLookaheadDistance(0.5, 1.2, 0.35, 1.2), 0.6);
  EXPECT_DOUBLE_EQ(agv_nav_core::computeLookaheadDistance(-5.0, 1.2, 0.35, 1.2), 1.2);
}

/** Lookahead noktasi iki yol noktasi arasinda, tam cember uzerinde bulunur. */
TEST(PurePursuit, LookaheadPointIsInterpolatedOnCircle)
{
  std::vector<PathSample> horizon;
  for (int i = 0; i <= 10; ++i) {
    horizon.push_back({{i * 0.3, 0.1}, i * 0.3, static_cast<std::size_t>(i)});
  }
  const Point2D point = agv_nav_core::findLookaheadPoint(horizon, 1.0);
  EXPECT_NEAR(std::hypot(point.x_m, point.y_m), 1.0, 1e-9);
  EXPECT_GT(point.x_m, 0.0);
}

/** Yolun sonu cemberin icindeyse son nokta doner. */
TEST(PurePursuit, LookaheadFallsBackToLastPoint)
{
  const std::vector<PathSample> horizon{{{0.1, 0.0}, 0.0, 0}, {{0.2, 0.0}, 0.1, 1}};
  const Point2D point = agv_nav_core::findLookaheadPoint(horizon, 1.0);
  EXPECT_DOUBLE_EQ(point.x_m, 0.2);
}

/** Egrilik soldaki nokta icin pozitif, duz ilerideki nokta icin sifirdir. */
TEST(PurePursuit, CurvatureSignAndMagnitude)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computeCurvature({1.0, 0.0}), 0.0);
  EXPECT_NEAR(agv_nav_core::computeCurvature({1.0, 1.0}), 1.0, 1e-12);
  EXPECT_LT(agv_nav_core::computeCurvature({1.0, -0.5}), 0.0);
  EXPECT_DOUBLE_EQ(agv_nav_core::computeCurvature({0.0, 0.0}), 0.0);
}

/** Geri suruste yon hatasi arka eksene gore olculur. */
TEST(PurePursuit, HeadingErrorWhenReversing)
{
  EXPECT_NEAR(agv_nav_core::computeHeadingError({-1.0, 0.0}, true), 0.0, 1e-12);
  EXPECT_NEAR(agv_nav_core::computeHeadingError({-1.0, 0.1}, true), -std::atan(0.1), 1e-12);
  EXPECT_NEAR(agv_nav_core::computeHeadingError({1.0, 1.0}, false), M_PI / 4.0, 1e-12);
}
