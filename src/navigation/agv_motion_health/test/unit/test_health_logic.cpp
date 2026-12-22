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

#include "agv_motion_health/health_logic.hpp"
#include "gtest/gtest.h"

/** Tek teker alarmi cevreye gore patinaji gizlememelidir. */
TEST(HealthLogic, ReportsBothSlipTogetherWithOneWheelSlip)
{
  agv_motion_health::HealthParams params;
  params.half_track_m = 0.26;
  params.min_command_mps = 0.02;
  params.ramp_time_s = 0.0;
  params.stall = {0.05, 0.5};
  params.yaw = {0.08, 1.0};
  params.slip = {0.08, 1.0};
  params.tilt_threshold_rad = 0.05;
  params.tilt_hold_time_s = 0.5;
  agv_motion_health::HealthLogic logic(params);
  agv_motion_health::HealthInput input;
  input.dt_s = 0.05;
  input.commanded_linear_mps = 0.4;
  input.encoder_linear_mps = 0.4;
  input.encoder_angular_rad_s = 0.5;
  input.reference_linear_mps = 0.05;
  input.is_reference_valid = true;
  agv_motion_health::HealthOutput output;
  for (int step = 0; step < 20; ++step) {
    output = logic.step(input);
  }
  EXPECT_TRUE(output.classification & agv_motion_health::kClassSlipOne);
  EXPECT_TRUE(output.classification & agv_motion_health::kClassSlipBoth);
}
