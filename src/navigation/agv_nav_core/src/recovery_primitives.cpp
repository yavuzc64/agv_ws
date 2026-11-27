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

#include "agv_nav_core/recovery_primitives.hpp"

#include <algorithm>
#include <cmath>

namespace agv_nav_core
{

namespace
{

/** Tek tekeri verilen cevre hizinda donduren govde hizini dondurur; diger teker durur. */
Twist2D makeSingleWheelTwist(double wheel_speed_mps, double track_width_m, bool is_left_wheel)
{
  // v_sag = v + w W / 2, v_sol = v - w W / 2. Bir teker s, digeri 0 ise v = s / 2 ve
  // w = +s / W (sag teker) ya da -s / W (sol teker).
  const double angular_rad_s = wheel_speed_mps / track_width_m;
  return {wheel_speed_mps / 2.0, is_left_wheel ? -angular_rad_s : angular_rad_s};
}

}  // namespace

/**
 * Takilma sinifina gore manevra sirasini dondurur. Her sira yardim cagrisiyla biter. Geri gidise
 * izin yoksa (arkada haritaya gore yer yok) geri giden manevralar (R2, R4) siraya girmez.
 */
std::vector<Primitive> selectLadder(uint8_t classification, bool is_reverse_allowed)
{
  std::vector<Primitive> ladder;
  if (classification & kPathBlockedBit) {
    // Onu ya da donusu yasak bolgeye giriyor: ileri manevralar bolgeye surer, yalniz kisa geri.
    ladder = {Primitive::R0_STOP, Primitive::R2_BACKTRACK};
  } else if (classification & kSlipOneBit) {
    ladder = {Primitive::R0_STOP, Primitive::R6_WHEEL_TEST, Primitive::R4_ROCK,
      Primitive::R2_BACKTRACK};
  } else if (classification & kSlipBothBit) {
    // Iki teker de bostaysa yazilimin yapabilecegi azdir: yalniz sallama denenir.
    ladder = {Primitive::R0_STOP, Primitive::R4_ROCK};
  } else if (classification & kStallBit) {
    ladder = {Primitive::R0_STOP, Primitive::R4_ROCK, Primitive::R2_BACKTRACK};
  } else {
    ladder = {Primitive::R0_STOP, Primitive::R4_ROCK};
  }
  if (!is_reverse_allowed) {
    ladder.erase(
      std::remove_if(
        ladder.begin(), ladder.end(), [](Primitive primitive) {
          return primitive == Primitive::R2_BACKTRACK || primitive == Primitive::R4_ROCK;
        }), ladder.end());
  }
  ladder.push_back(Primitive::R7_HELP);
  return ladder;
}

/**
 * Zamana bagli (acik cevrim) manevralarin komutunu dondurur: R0 dur, R4 sallama. Diger
 * manevralar icin hemen bitmis doner.
 */
PrimitiveCommand computeOpenLoopCommand(
  Primitive primitive, double elapsed_s, const PrimitiveParams & params)
{
  switch (primitive) {
    case Primitive::R0_STOP:
      return {{}, elapsed_s >= params.settle_time_s};
    case Primitive::R4_ROCK: {
        // geri - ileri - bekle - ileri - ileri: kisa geri hamlenin ivmesi tekeri oluktan cikarir;
        // beklemeden sonraki uzun ileri hamle ikinci bir geri gidis olmadan engeli asar.
        const double first_end_s = params.rock_back_time_s + params.rock_forward_time_s;
        const double wait_end_s = first_end_s + params.rock_wait_time_s;
        const double end_s = wait_end_s + 2.0 * params.rock_forward_time_s;
        double speed_mps = params.rock_speed_mps;
        if (elapsed_s < params.rock_back_time_s) {
          speed_mps = -params.rock_speed_mps;
        } else if (elapsed_s >= first_end_s && elapsed_s < wait_end_s) {
          speed_mps = 0.0;
        }
        return {{speed_mps, 0.0}, elapsed_s >= end_s};
      }
    default:
      return {{}, true};
  }
}

/** R6 testinin gecen sureye gore evresini dondurur: sol darbe, sag darbe, cikis, bitti. */
WheelTestPhase selectWheelTestPhase(double elapsed_s, const PrimitiveParams & params)
{
  if (elapsed_s < params.wheel_test_pulse_s) {
    return WheelTestPhase::LEFT_PULSE;
  }
  if (elapsed_s < 2.0 * params.wheel_test_pulse_s) {
    return WheelTestPhase::RIGHT_PULSE;
  }
  if (elapsed_s < 2.0 * params.wheel_test_pulse_s + params.wheel_test_drive_s) {
    return WheelTestPhase::DRIVE;
  }
  return WheelTestPhase::FINISHED;
}

/**
 * R6 tek teker cekis testinin komutunu dondurur: once sol, sonra sag tekere kisa darbe; gyro
 * tepkisi veren teker cekislidir ve cikis evresinde yalniz o tekerle yay cizilir.
 */
PrimitiveCommand computeWheelTestCommand(
  double elapsed_s, const PrimitiveParams & params, bool is_left_wheel_better)
{
  switch (selectWheelTestPhase(elapsed_s, params)) {
    case WheelTestPhase::LEFT_PULSE:
      return {makeSingleWheelTwist(params.wheel_test_speed_mps, params.track_width_m, true),
        false};
    case WheelTestPhase::RIGHT_PULSE:
      return {makeSingleWheelTwist(params.wheel_test_speed_mps, params.track_width_m, false),
        false};
    case WheelTestPhase::DRIVE:
      return {makeSingleWheelTwist(
          params.wheel_test_speed_mps, params.track_width_m, is_left_wheel_better), false};
    default:
      return {{}, true};
  }
}

}  // namespace agv_nav_core
