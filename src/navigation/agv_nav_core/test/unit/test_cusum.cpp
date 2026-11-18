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
#include <random>

#include "gtest/gtest.h"

#include "agv_nav_core/cusum.hpp"

using agv_nav_core::Cusum;

/** Sifir ortalamali gurultu nu'nun altinda kaldikca birikmez ve alarm vermez. */
TEST(Cusum, NoiseBelowDriftNeverAlarms)
{
  Cusum detector(0.05, 0.5);
  std::mt19937 generator(7);
  std::normal_distribution<double> noise(0.0, 0.015);
  for (int i = 0; i < 20000; ++i) {
    detector.update(noise(generator));
    ASSERT_FALSE(detector.isAlarm());
  }
}

/** Basamak artik beklenen gecikmeyle alarm verir: h / (r - nu) adim. */
TEST(Cusum, StepResidualAlarmsAfterExpectedDelay)
{
  Cusum detector(0.05, 0.5);
  int steps = 0;
  while (!detector.isAlarm() && steps < 1000) {
    detector.update(0.30);
    ++steps;
  }
  EXPECT_EQ(steps, 3);   // 0.25 birikim/adim: 0.75 > 0.5 ucuncu adimda
}

/** Yavas artan kucuk artik da sonunda alarm verir. */
TEST(Cusum, SlowRampAlsoAlarms)
{
  Cusum detector(0.05, 0.5);
  int steps = 0;
  while (!detector.isAlarm() && steps < 10000) {
    detector.update(0.0001 * steps);
    ++steps;
  }
  EXPECT_LT(steps, 10000);
  EXPECT_GT(steps, 500);   // artik nu'yu ancak 500. adimda gecer
}

/** Sifirlama birikimi ve alarmi temizler; isaret onemsizdir (mutlak deger). */
TEST(Cusum, ResetClearsAndSignIsIgnored)
{
  Cusum detector(0.05, 0.5);
  for (int i = 0; i < 5; ++i) {
    detector.update(-0.4);
  }
  EXPECT_TRUE(detector.isAlarm());
  detector.reset();
  EXPECT_FALSE(detector.isAlarm());
  EXPECT_DOUBLE_EQ(detector.value(), 0.0);
}
