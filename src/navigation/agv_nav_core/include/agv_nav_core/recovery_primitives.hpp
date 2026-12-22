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

#ifndef AGV_NAV_CORE__RECOVERY_PRIMITIVES_HPP_
#define AGV_NAV_CORE__RECOVERY_PRIMITIVES_HPP_

#include <cstdint>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Kurtarma manevralari; degerler agv_nav_msgs/action/Recover PRIMITIVE_* ile aynidir. */
enum class Primitive : uint8_t
{
  R0_STOP = 0,
  R2_BACKTRACK = 2,
  R4_ROCK = 4,
  R6_WHEEL_TEST = 6,
  R7_HELP = 7,
};

/** Takilma sinifi bitleri; degerler agv_nav_msgs/MotionHealth CLASS_* ile aynidir. */
constexpr uint8_t kStallBit = 1;
constexpr uint8_t kSlipOneBit = 2;
constexpr uint8_t kSlipBothBit = 4;
constexpr uint8_t kPathBlockedBit = 16;  /**< Controller tikali; agv_manager bildirir. */

/** Acik cevrim manevralarin ayarlari (tasarim 6.4, 6.6). */
struct PrimitiveParams
{
  double settle_time_s{0.0};        /**< R0 ve manevra aralari bekleme [s]. */
  double rock_speed_mps{0.0};       /**< R4 darbe hizi [m/s]. */
  double rock_forward_time_s{0.0};  /**< R4 ileri hamle suresi [s]. */
  double rock_back_time_s{0.0};     /**< R4 geri hamle suresi [s]; sira bununla baslar. */
  double rock_wait_time_s{0.0};     /**< R4 ilk ileri hamleden sonraki bekleme [s]. */
  double wheel_test_speed_mps{0.0}; /**< R6 tek teker cevre hizi [m/s]. */
  double wheel_test_pulse_s{0.0};   /**< R6 bir tekerin darbe suresi [s]. */
  double wheel_test_drive_s{0.0};   /**< R6 cekisli tekerle cikis suresi [s]. */
  double track_width_m{0.0};        /**< Etkin iz genisligi [m]. */
  /** R4 beklemeden sonraki uzun ileri hamle [s]; negatif: 2 x rock_forward_time, 0: yok. */
  double rock_second_time_s{-1.0};
  /** R6 bias disindaki tekerin darbe suresi [s]; negatif: wheel_test_pulse ile ayni. */
  double wheel_test_short_pulse_s{-1.0};
  int wheel_test_bias{0};           /**< R6 uzun darbenin donus yonu: +1 sol, -1 sag, 0 yok. */
  double wheel_test_straight_s{0.0};  /**< R6 sonundaki duz hamle [s]; 0: yok. */
};

/** Bir manevranin o anki komutu. */
struct PrimitiveCommand
{
  Twist2D twist;            /**< Istenen hiz. */
  bool is_finished{false};  /**< Manevra suresini doldurdu mu. */
};

PrimitiveParams fitRockToFreeSpace(
  const PrimitiveParams & params, double front_free_m, double clearance_m,
  double slip_allowance_m, double min_forward_time_s);

/** R6 tek teker testinin evresi. */
enum class WheelTestPhase
{
  LEFT_PULSE,
  RIGHT_PULSE,
  DRIVE,
  STRAIGHT,
  FINISHED,
};

double wheelTestPulseTime(const PrimitiveParams & params, bool is_left_wheel);
std::vector<Primitive> selectLadder(uint8_t classification, bool is_reverse_allowed);
PrimitiveCommand computeOpenLoopCommand(
  Primitive primitive, double elapsed_s, const PrimitiveParams & params);
WheelTestPhase selectWheelTestPhase(double elapsed_s, const PrimitiveParams & params);
PrimitiveCommand computeWheelTestCommand(
  double elapsed_s, const PrimitiveParams & params, bool is_left_wheel_better);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__RECOVERY_PRIMITIVES_HPP_
