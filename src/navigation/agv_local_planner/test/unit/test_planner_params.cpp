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

#include <memory>

#include "gtest/gtest.h"

#include "agv_local_planner/planner_params.hpp"
#include "rclcpp/rclcpp.hpp"

/** Testler icin rclcpp'yi bir kez baslatip kapatir. */
class PlannerParamsTest : public ::testing::Test
{
protected:
  /** rclcpp baglamini baslatir. */
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  /** rclcpp baglamini kapatir. */
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

/** Parametreler eklenti adiyla oneklenir ve varsayilanlar tutarlidir. */
TEST_F(PlannerParamsTest, DefaultsAreDeclaredUnderPluginName)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("params_defaults");
  const auto params = agv_local_planner::loadPlannerParams(*node, "FollowPath");
  EXPECT_TRUE(node->has_parameter("FollowPath.v_max"));
  EXPECT_GT(params.max_linear_mps, 0.0);
  EXPECT_LT(params.tracking.pivot_exit_rad, params.tracking.pivot_enter_rad);
  EXPECT_LT(params.lookahead_min_m, params.lookahead_max_m);
  EXPECT_LE(params.pivot.decel_rad_s2, params.limits.angular_accel_rad_s2);
  EXPECT_TRUE(params.tracking.allow_pivot);
}

/** Iki profil ayni dugumde birbirinden bagimsiz degerler tasir. */
TEST_F(PlannerParamsTest, ProfilesAreIndependent)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {{"ElevatorApproach.allow_pivot", false}, {"ElevatorApproach.v_max", 0.15}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("params_profiles", options);
  const auto follow = agv_local_planner::loadPlannerParams(*node, "FollowPath");
  const auto elevator = agv_local_planner::loadPlannerParams(*node, "ElevatorApproach");
  EXPECT_TRUE(follow.tracking.allow_pivot);
  EXPECT_FALSE(elevator.tracking.allow_pivot);
  EXPECT_DOUBLE_EQ(elevator.max_linear_mps, 0.15);
  EXPECT_DOUBLE_EQ(follow.max_linear_mps, 0.3);
}

/** Ayni profil ikinci kez yuklenince parametre yeniden tanimlanmaz. */
TEST_F(PlannerParamsTest, ReloadDoesNotRedeclare)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("params_reload");
  agv_local_planner::loadPlannerParams(*node, "FollowPath");
  EXPECT_NO_THROW(agv_local_planner::loadPlannerParams(*node, "FollowPath"));
}
