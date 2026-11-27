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
 * Takilma sinifina gore manevra sirasini dondurur (tasarim 6.4). Her sira yardim cagrisiyla
 * biter; yuksek hizli darbe (R5) yalniz acikca etkinse siraya girer.
 */
std::vector<Primitive> selectLadder(uint8_t classification, bool is_burst_enabled)
{
  std::vector<Primitive> ladder;
  if (classification & kPathBlockedBit) {
    // Onu ya da donusu yasak bolgeye giriyor: ileri manevralar bolgeye surer, yalniz kisa geri.
    return {Primitive::R0_STOP, Primitive::R2_BACKTRACK, Primitive::R7_HELP};
  }
  if (classification & kSlipOneBit) {
    ladder = {Primitive::R0_STOP, Primitive::R6_WHEEL_TEST, Primitive::R2_BACKTRACK};
  } else if (classification & kSlipBothBit) {
    // Iki teker de bostaysa yazilimin yapabilecegi azdir: yalniz sallama denenir.
    ladder = {Primitive::R0_STOP, Primitive::R4_ROCK};
  } else if (classification & kStallBit) {
    ladder = {Primitive::R0_STOP, Primitive::R2_BACKTRACK, Primitive::R3_WIGGLE,
      Primitive::R4_ROCK};
  } else {
    ladder = {Primitive::R0_STOP, Primitive::R1_RETRY};
  }
  // Darbe yalniz takilma ve patinaj siniflarinda (esik gibi engeller) son basamaktir.
  if (is_burst_enabled && (classification & (kSlipOneBit | kSlipBothBit | kStallBit))) {
    ladder.push_back(Primitive::R5_BURST);
  }
  ladder.push_back(Primitive::R7_HELP);
  return ladder;
}

/**
 * Zamana bagli (acik cevrim) manevralarin komutunu dondurur: R0 dur, R1 yeniden deneme, R3
 * ilerleyen salinim, R4 sallama, R5 darbe. Diger manevralar icin hemen bitmis doner.
 */
PrimitiveCommand computeOpenLoopCommand(
  Primitive primitive, double elapsed_s, const PrimitiveParams & params)
{
  switch (primitive) {
    case Primitive::R0_STOP:
      return {{}, elapsed_s >= params.settle_time_s};
    case Primitive::R1_RETRY:
      return {{params.retry_speed_mps, 0.0}, elapsed_s >= params.retry_time_s};
    case Primitive::R3_WIGGLE: {
        // Ileri giderken donus sirayla degisir: once yarim dilim sola, sonra tam dilim saga,
        // yarim dilim sola; yon basa doner. v = 0.15 ve w = 0.6 iken dis teker yaklasik 0.31,
        // ic teker yaklasik 0 m/s doner: tekerler esige sirayla yuk bindirir.
        const double cycle_s = 2.0 * params.wiggle_segment_s;
        const double phase = std::fmod(elapsed_s, cycle_s) / params.wiggle_segment_s;
        const double sign = (phase < 0.5 || phase >= 1.5) ? 1.0 : -1.0;
        return {{params.wiggle_speed_mps, sign * params.wiggle_rate_rad_s},
          elapsed_s >= cycle_s * params.wiggle_cycles};
      }
    case Primitive::R4_ROCK: {
        // Ileri ve geri darbeler; genlik her turda artar ve son turda rock_speed'e ulasir. Son
        // turdan sonra bir ileri darbe daha verilir: manevra engelin gecis yonunde biter.
        const double cycle_s = 2.0 * params.rock_pulse_time_s;
        const int cycle = static_cast<int>(elapsed_s / cycle_s);
        const bool is_forward = std::fmod(elapsed_s, cycle_s) < params.rock_pulse_time_s;
        const double amplitude_mps = std::max(
          params.rock_speed_mps * std::min(cycle + 1, params.rock_cycles) /
          std::max(params.rock_cycles, 1), params.rock_min_speed_mps);
        return {{is_forward ? amplitude_mps : -amplitude_mps, 0.0},
          elapsed_s >= cycle_s * params.rock_cycles + params.rock_pulse_time_s};
      }
    case Primitive::R5_BURST:
      return {{params.burst_speed_mps, 0.0}, elapsed_s >= params.burst_time_s};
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

/** Darbe sirasinda kurtulan robotun durana kadar alacagi en uzun yolu dondurur [m]. */
double computeBurstOvershoot(double speed_mps, double detection_delay_s, double decel_mps2)
{
  // Algilama gecikmesi boyunca hiz sabit kalir, sonra sabit ivmeyle durulur:
  // d = v T_alg + v^2 / (2 a) (tasarim 6.4).
  return speed_mps * detection_delay_s + speed_mps * speed_mps / (2.0 * decel_mps2);
}

/** Darbe yonundeki serbest mesafe tasma + paydan buyukse darbeye izin verir. */
bool isBurstAllowed(
  double free_distance_m, double speed_mps, double detection_delay_s, double decel_mps2,
  double margin_m)
{
  if (!std::isfinite(free_distance_m)) {
    return false;
  }
  return free_distance_m >
         computeBurstOvershoot(speed_mps, detection_delay_s, decel_mps2) + margin_m;
}

}  // namespace agv_nav_core
