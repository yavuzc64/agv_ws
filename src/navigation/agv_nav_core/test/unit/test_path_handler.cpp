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

#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/path_handler.hpp"

using agv_nav_core::PathHandler;
using agv_nav_core::Pose2D;

namespace
{

/** x ekseni boyunca esit aralikli duz bir yol uretir. */
std::vector<Pose2D> makeStraightPath(int count, double spacing_m)
{
  std::vector<Pose2D> path;
  for (int i = 0; i < count; ++i) {
    path.push_back({i * spacing_m, 0.0, 0.0});
  }
  return path;
}

}  // namespace

/** Kalan uzunluk robot ilerledikce azalir. */
TEST(PathHandler, RemainingLengthShrinksWithProgress)
{
  PathHandler handler;
  handler.setPath(makeStraightPath(11, 0.1));
  EXPECT_NEAR(handler.remainingLength(), 1.0, 1e-9);
  handler.updateClosestIndex({0.52, 0.05}, 1.0);
  EXPECT_EQ(handler.closestIndex(), 5u);
  EXPECT_NEAR(handler.remainingLength(), 0.5, 1e-9);
}

/** Kendi ustunden gecen yolda indeks pencerenin disindaki yakin noktaya atlamaz. */
TEST(PathHandler, IndexDoesNotJumpOnSelfCrossingPath)
{
  std::vector<Pose2D> path = makeStraightPath(21, 0.1);
  for (int i = 1; i <= 20; ++i) {
    path.push_back({2.0, i * 0.1, 0.0});
  }
  for (int i = 1; i <= 30; ++i) {
    path.push_back({2.0 - i * 0.1, 2.0 - i * 0.1, 0.0});
  }
  PathHandler handler;
  handler.setPath(path);
  handler.updateClosestIndex({0.0, 0.0}, 0.5);
  EXPECT_EQ(handler.closestIndex(), 0u);
  for (int step = 1; step <= 10; ++step) {
    handler.updateClosestIndex({step * 0.1, 0.0}, 0.5);
  }
  EXPECT_EQ(handler.closestIndex(), 10u);
  handler.updateClosestIndex({1.0, 0.02}, 0.5);
  EXPECT_EQ(handler.closestIndex(), 10u);
}

/** Indeks hicbir zaman geriye gitmez. */
TEST(PathHandler, IndexNeverMovesBackward)
{
  PathHandler handler;
  handler.setPath(makeStraightPath(11, 0.1));
  handler.updateClosestIndex({0.6, 0.0}, 1.0);
  handler.updateClosestIndex({0.2, 0.0}, 1.0);
  EXPECT_EQ(handler.closestIndex(), 6u);
}

/** Ufuk noktalari robot cercevesindedir ve ufuk mesafesinde kesilir. */
TEST(PathHandler, HorizonIsInRobotFrameAndBounded)
{
  PathHandler handler;
  handler.setPath(makeStraightPath(51, 0.1));
  const auto horizon = handler.buildHorizon({0.0, 0.5, 0.0}, 1.0);
  ASSERT_FALSE(horizon.empty());
  EXPECT_NEAR(horizon.front().position.y_m, -0.5, 1e-9);
  EXPECT_LE(horizon.back().distance_m, 1.0 + 1e-9);
  EXPECT_EQ(horizon.size(), 11u);
}

/** Bos yol guvenli varsayilanlar dondurur. */
TEST(PathHandler, EmptyPathIsHandled)
{
  PathHandler handler;
  EXPECT_TRUE(handler.isEmpty());
  EXPECT_EQ(handler.updateClosestIndex({0, 0}, 1.0), 0u);
  EXPECT_TRUE(handler.buildHorizon({}, 1.0).empty());
}
