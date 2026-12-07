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
        const double second_s = params.rock_second_time_s < 0.0 ?
          2.0 * params.rock_forward_time_s : params.rock_second_time_s;
        const double end_s = second_s > 0.0 ? wait_end_s + second_s : first_end_s;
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

/**
 * R4 ileri hamlelerini onde olculen bosluga gore kisaltir; hic uzatmaz. Izin verilen ileri yol
 * bosluk + geri hamle - clearance + slip_allowance'tir: patinaj cozulene kadar komut edilen yolun
 * bir kismi gidilmez. Sure kisaldikca once hamleler kisalir, iki hamleye min_forward_time kadar
 * yer kalmayinca tek ileri hamle yapilir.
 */
PrimitiveParams fitRockToFreeSpace(
  const PrimitiveParams & params, double front_free_m, double clearance_m,
  double slip_allowance_m, double min_forward_time_s)
{
  PrimitiveParams fitted = params;
  const double full_s = params.rock_forward_time_s;
  if (params.rock_speed_mps <= 0.0) {
    return fitted;
  }
  const double back_m = params.rock_speed_mps * params.rock_back_time_s;
  const double budget_m = front_free_m + back_m - clearance_m + slip_allowance_m;
  const double total_s = std::max(budget_m, 0.0) / params.rock_speed_mps;
  if (total_s >= 3.0 * full_s) {
    return fitted;
  }
  if (total_s >= 2.0 * min_forward_time_s) {
    fitted.rock_forward_time_s = std::clamp(total_s / 3.0, min_forward_time_s, full_s);
    fitted.rock_second_time_s = total_s - fitted.rock_forward_time_s;
  } else {
    fitted.rock_forward_time_s = std::min(total_s, full_s);
    fitted.rock_second_time_s = 0.0;
  }
  return fitted;
}

/** Bir tekerin darbe suresi: bias yonune donduren teker uzun, digeri kisa surer. */
double wheelTestPulseTime(const PrimitiveParams & params, bool is_left_wheel)
{
  // Sol teker tek basina donunce robot saga doner.
  const bool is_short = params.wheel_test_short_pulse_s >= 0.0 &&
    (is_left_wheel ? params.wheel_test_bias > 0 : params.wheel_test_bias < 0);
  return is_short ? params.wheel_test_short_pulse_s : params.wheel_test_pulse_s;
}

/** R6 testinin evresini dondurur: sol darbe, sag darbe, cikis, duz hamle, bitti. */
WheelTestPhase selectWheelTestPhase(double elapsed_s, const PrimitiveParams & params)
{
  double end_s = wheelTestPulseTime(params, true);
  if (elapsed_s < end_s) {
    return WheelTestPhase::LEFT_PULSE;
  }
  end_s += wheelTestPulseTime(params, false);
  if (elapsed_s < end_s) {
    return WheelTestPhase::RIGHT_PULSE;
  }
  end_s += params.wheel_test_drive_s;
  if (elapsed_s < end_s) {
    return WheelTestPhase::DRIVE;
  }
  if (elapsed_s < end_s + params.wheel_test_straight_s) {
    return WheelTestPhase::STRAIGHT;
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
    case WheelTestPhase::STRAIGHT:
      return {{params.wheel_test_speed_mps, 0.0}, false};
    default:
      return {{}, true};
  }
}

}  // namespace agv_nav_core
