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
  R1_RETRY = 1,
  R2_BACKTRACK = 2,
  R3_WIGGLE = 3,
  R4_ROCK = 4,
  R5_BURST = 5,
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
  double retry_speed_mps{0.0};      /**< R1 hizi [m/s]. */
  double retry_time_s{0.0};         /**< R1 suresi [s]. */
  double wiggle_speed_mps{0.0};     /**< R3 salinim sirasinda ileri hiz [m/s]. */
  double wiggle_rate_rad_s{0.0};    /**< R3 donme hizi buyuklugu [rad/s]. */
  double wiggle_segment_s{0.0};     /**< R3 bir yone donus dilimi [s]. */
  int wiggle_cycles{0};             /**< R3 sag-sol tur sayisi. */
  double rock_speed_mps{0.0};       /**< R4 son turdaki darbe hizi [m/s]. */
  double rock_min_speed_mps{0.0};   /**< R4 darbelerinin taban hizi [m/s]; ilk tur da buna cikar. */
  double rock_pulse_time_s{0.0};    /**< R4 bir darbenin suresi [s]. */
  int rock_cycles{0};               /**< R4 tur sayisi. */
  double burst_speed_mps{0.0};      /**< R5 darbe hizi [m/s]. */
  double burst_time_s{0.0};         /**< R5 en uzun darbe suresi [s]. */
  double wheel_test_speed_mps{0.0}; /**< R6 tek teker cevre hizi [m/s]. */
  double wheel_test_pulse_s{0.0};   /**< R6 bir tekerin darbe suresi [s]. */
  double wheel_test_drive_s{0.0};   /**< R6 cekisli tekerle cikis suresi [s]. */
  double track_width_m{0.0};        /**< Etkin iz genisligi [m]. */
};

/** Bir manevranin o anki komutu. */
struct PrimitiveCommand
{
  Twist2D twist;            /**< Istenen hiz. */
  bool is_finished{false};  /**< Manevra suresini doldurdu mu. */
};

/** R6 tek teker testinin evresi. */
enum class WheelTestPhase
{
  LEFT_PULSE,
  RIGHT_PULSE,
  DRIVE,
  FINISHED,
};

std::vector<Primitive> selectLadder(uint8_t classification, bool is_burst_enabled);
PrimitiveCommand computeOpenLoopCommand(
  Primitive primitive, double elapsed_s, const PrimitiveParams & params);
WheelTestPhase selectWheelTestPhase(double elapsed_s, const PrimitiveParams & params);
PrimitiveCommand computeWheelTestCommand(
  double elapsed_s, const PrimitiveParams & params, bool is_left_wheel_better);
double computeBurstOvershoot(double speed_mps, double detection_delay_s, double decel_mps2);
bool isBurstAllowed(
  double free_distance_m, double speed_mps, double detection_delay_s, double decel_mps2,
  double margin_m);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__RECOVERY_PRIMITIVES_HPP_
