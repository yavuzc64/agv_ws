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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "agv_nav_core/scan_shift.hpp"

namespace
{

using agv_nav_core::Point2D;
using agv_nav_core::ScanShiftParams;
using agv_nav_core::ScanShiftSearch;

const Point2D kLidar{0.25, 0.0};

/** (x, y, yaw) pozundaki robotun, x = +-end ve y = +-side duvarli odada gordugu noktalar. */
std::vector<Point2D> scanRoom(double x, double y, double yaw, double end, double side)
{
  std::vector<Point2D> points;
  for (int i = -540; i <= 540; ++i) {
    const double angle = i * 0.25 * M_PI / 180.0;
    const double origin_x = x + std::cos(yaw) * kLidar.x_m;
    const double origin_y = y + std::sin(yaw) * kLidar.x_m;
    const double dx = std::cos(angle + yaw);
    const double dy = std::sin(angle + yaw);
    double range = std::numeric_limits<double>::infinity();
    if (std::abs(dx) > 1e-9) {
      range = std::min(range, ((dx > 0 ? end : -end) - origin_x) / dx);
    }
    if (std::abs(dy) > 1e-9) {
      range = std::min(range, ((dy > 0 ? side : -side) - origin_y) / dy);
    }
    if (range < 10.0) {
      points.push_back(
        {kLidar.x_m + range * std::cos(angle), kLidar.y_m + range * std::sin(angle)});
    }
  }
  return points;
}

}  // namespace

/** Ileri, geri ve donerken yapilan oteleme bulunur. */
TEST(ScanShift, FindsTranslationInRoom)
{
  const ScanShiftParams params;
  for (const double x : {0.36, -0.3, 0.0}) {
    const auto reference = agv_nav_core::buildRangeProfile(
      scanRoom(0.0, 0.0, 0.0, 4.0, 1.5), kLidar, params);
    const auto shift = agv_nav_core::estimateScanShift(
      scanRoom(x, 0.06, 0.2, 4.0, 1.5), kLidar, reference, 0.2, ScanShiftSearch(), params);
    ASSERT_TRUE(shift.has_value()) << "x = " << x;
    EXPECT_NEAR(shift->x_m, x, 0.03);
    EXPECT_NEAR(shift->y_m, 0.06, 0.03);
  }
}

/** Ileri yonde ozelligi olmayan koridorda sonuc verilmez. */
TEST(ScanShift, FeaturelessCorridorGivesNothing)
{
  const ScanShiftParams params;
  const auto reference = agv_nav_core::buildRangeProfile(
    scanRoom(0.0, 0.0, 0.0, 100.0, 1.5), kLidar, params);
  EXPECT_FALSE(
    agv_nav_core::estimateScanShift(
      scanRoom(0.3, 0.0, 0.0, 100.0, 1.5), kLidar, reference, 0.0, ScanShiftSearch(),
      params).has_value());
}

/** Referans yoksa ya da nokta azsa sonuc verilmez. */
TEST(ScanShift, MissingDataGivesNothing)
{
  const ScanShiftParams params;
  EXPECT_FALSE(
    agv_nav_core::estimateScanShift(
      scanRoom(0.0, 0.0, 0.0, 4.0, 1.5), kLidar, {}, 0.0, ScanShiftSearch(), params).has_value());
}
