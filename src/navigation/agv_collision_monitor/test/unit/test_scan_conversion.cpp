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
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "agv_collision_monitor/scan_conversion.hpp"

using agv_collision_monitor::PlanarTransform;
using agv_collision_monitor::ScanGeometry;

namespace
{
const ScanGeometry kGeometry{-M_PI / 2.0, M_PI / 2.0, 0.05, 10.0};
}  // namespace

/** Duz monte lidarda isinlar oteleme eklenerek base_link'e tasinir. */
TEST(ScanConversion, UprightLidarIsTranslated)
{
  const PlanarTransform transform{1.0, 0.0, 0.0, 1.0, 0.25, 0.0};
  const auto points =
    agv_collision_monitor::convertScanToPoints({1.0F, 2.0F, 1.0F}, kGeometry, transform);
  ASSERT_EQ(points.size(), 3u);
  EXPECT_NEAR(points[0].y_m, -1.0, 1e-6);
  EXPECT_NEAR(points[1].x_m, 2.25, 1e-6);
  EXPECT_NEAR(points[2].y_m, 1.0, 1e-6);
}

/** Ters monte (roll = pi) lidarda tarama y ekseni isaret degistirir. */
TEST(ScanConversion, UpsideDownLidarMirrorsY)
{
  const PlanarTransform transform{1.0, 0.0, 0.0, -1.0, 0.25, 0.0};
  const auto points =
    agv_collision_monitor::convertScanToPoints({1.0F, 2.0F, 1.0F}, kGeometry, transform);
  ASSERT_EQ(points.size(), 3u);
  EXPECT_NEAR(points[0].y_m, 1.0, 1e-6);
  EXPECT_NEAR(points[2].y_m, -1.0, 1e-6);
  EXPECT_NEAR(points[1].x_m, 2.25, 1e-6);
}

/** Sonlu olmayan ve menzil disi isinlar atilir. */
TEST(ScanConversion, InvalidRangesAreDropped)
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto points = agv_collision_monitor::convertScanToPoints(
    {inf, nan, 0.01F, 20.0F, 1.0F}, kGeometry, PlanarTransform{});
  EXPECT_EQ(points.size(), 1u);
}
