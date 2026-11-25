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

#include "agv_recovery/stuck_ladder.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace agv_recovery
{

using agv_nav_core::Pose2D;
using agv_nav_core::Primitive;
using agv_nav_core::PrimitiveCommand;

namespace
{

/** Iki pozun konumlari arasindaki uzaklik [m]. */
double distanceBetweenPoses(const Pose2D & first, const Pose2D & second)
{
  return std::hypot(second.x_m - first.x_m, second.y_m - first.y_m);
}

/** Aciyi (-pi, pi] araligina getirir. */
double wrapAngle(double angle_rad)
{
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

/** Basamagin gunluk adi. */
std::string primitiveName(Primitive primitive)
{
  switch (primitive) {
    case Primitive::R0_STOP: return "R0 dur";
    case Primitive::R1_RETRY: return "R1 yeniden deneme";
    case Primitive::R2_BACKTRACK: return "R2 izden geri";
    case Primitive::R3_WIGGLE: return "R3 caster salinimi";
    case Primitive::R4_ROCK: return "R4 sallama";
    case Primitive::R5_BURST: return "R5 darbe";
    case Primitive::R6_WHEEL_TEST: return "R6 tek teker testi";
    case Primitive::R7_HELP: return "R7 yardim";
  }
  return "?";
}

}  // namespace

/** Merdiveni siniftan kurar; R2 icin ters izi backup_distance ile kirpar. */
StuckLadder::StuckLadder(
  const LadderParams & params, uint8_t classification, const std::vector<Pose2D> & reversed_trail)
: StuckLadder(
    params, agv_nav_core::selectLadder(classification, params.burst_enabled), reversed_trail)
{
}

/** Verilen basamak sirasiyla kurar; R2 icin ters izi backup_distance ile kirpar. */
StuckLadder::StuckLadder(
  const LadderParams & params, std::vector<Primitive> ladder,
  const std::vector<Pose2D> & reversed_trail)
: params_(params),
  ladder_(std::move(ladder))
{
  double distance_m = 0.0;
  for (const Pose2D & pose : reversed_trail) {
    if (!trail_.empty()) {
      distance_m += distanceBetweenPoses(trail_.back(), pose);
      if (distance_m > params_.backup_distance_m) {
        break;
      }
    }
    trail_.push_back(pose);
  }
}

/** Basamak sirasini dondurur. */
const std::vector<Primitive> & StuckLadder::ladder() const
{
  return ladder_;
}

/** Bir kontrol adimi: suren basamagin komutunu uretir, bitince kurtulmayi olcer. */
LadderStep StuckLadder::update(const LadderInput & input)
{
  if (is_finished_) {
    return finish(false, "merdiven bitti");
  }
  LadderStep step;
  if (step_pending_) {
    startStep(input.pose);
    step.started_step = true;
  }
  const Primitive primitive = ladder_[step_index_];
  if (primitive == Primitive::R7_HELP) {
    return finish(false, "merdiven tukendi: yardim gerekli");
  }
  elapsed_s_ += input.dt_s;
  turned_rad_ += wrapAngle(input.pose.yaw_rad - last_yaw_rad_);
  last_yaw_rad_ = input.pose.yaw_rad;
  max_distance_m_ = std::max(max_distance_m_, distanceBetweenPoses(start_pose_, input.pose));
  if (input.is_stuck_alarm && elapsed_s_ > params_.alarm_grace_s) {
    alarm_seen_ = true;
  }

  const bool is_burst_blocked = primitive == Primitive::R5_BURST &&
    elapsed_s_ <= input.dt_s + 1e-9 &&
    !agv_nav_core::isBurstAllowed(
    input.front_free_m, params_.primitive.burst_speed_mps, params_.burst_detection_delay_s,
    params_.burst_decel_mps2, params_.burst_margin_m);
  PrimitiveCommand command;
  if (primitive == Primitive::R2_BACKTRACK) {
    command = computeBacktrack(input.pose);
  } else if (primitive == Primitive::R6_WHEEL_TEST) {
    command = computeWheelTest(input);
  } else if (is_burst_blocked) {
    command = {{}, true};
  } else {
    command = agv_nav_core::computeOpenLoopCommand(primitive, elapsed_s_, params_.primitive);
  }
  const bool is_timed_out = elapsed_s_ >= params_.primitive_timeout_s;
  step.primitive = primitive;
  step.attempt = attempt_;
  step.distance_m = max_distance_m_;
  step.turned_rad = turned_rad_;
  step.message = primitiveName(primitive);
  if (!command.is_finished && !is_timed_out) {
    step.command = command.twist;
    return step;
  }

  // R4 ileri geri sallar, R6 tek tekerle kisa yay cizer: net yer degistirmeleri kucuktur.
  const bool is_short_move =
    primitive == Primitive::R4_ROCK || primitive == Primitive::R6_WHEEL_TEST;
  const double release_m = is_short_move && params_.weak_release_distance_m > 0.0 ?
    params_.weak_release_distance_m : params_.release_distance_m;
  const bool freed = !isPreparationStep() && !alarm_seen_ && max_distance_m_ >= release_m;
  if (freed) {
    return finish(true, primitiveName(primitive) + " ile kurtuldu");
  }
  const bool can_retry = !isPreparationStep() && attempt_ < params_.max_attempts_per_step;
  if (can_retry) {
    ++attempt_;
  } else {
    ++step_index_;
    attempt_ = 1;
  }
  step_pending_ = true;
  return step;
}

/** Yeni basamagin sayaclarini sifirlar. */
void StuckLadder::startStep(const Pose2D & pose)
{
  step_pending_ = false;
  elapsed_s_ = 0.0;
  start_pose_ = pose;
  last_yaw_rad_ = pose.yaw_rad;
  max_distance_m_ = 0.0;
  turned_rad_ = 0.0;
  alarm_seen_ = false;
  trail_index_ = 0;
  left_response_rad_ = 0.0;
  right_response_rad_ = 0.0;
}

/**
 * R2: ters izi geri giderek pure pursuit ile izler. Hedef nokta robot cercevesine alinir;
 * cemberin egriligi kappa = 2 y / d^2, komut w = v kappa (v < 0). Iz yoksa basamak hemen biter.
 */
PrimitiveCommand StuckLadder::computeBacktrack(const Pose2D & pose)
{
  if (trail_.size() < 2) {
    return {{}, true};
  }
  while (trail_index_ + 1 < trail_.size() &&
    distanceBetweenPoses(pose, trail_[trail_index_]) < params_.backup_lookahead_m)
  {
    ++trail_index_;
  }
  const Pose2D & target = trail_[trail_index_];
  const double remaining_m = distanceBetweenPoses(pose, trail_.back());
  if (trail_index_ + 1 == trail_.size() && remaining_m < params_.backup_tolerance_m) {
    return {{}, true};
  }
  const double dx = target.x_m - pose.x_m;
  const double dy = target.y_m - pose.y_m;
  const double c = std::cos(pose.yaw_rad);
  const double s = std::sin(pose.yaw_rad);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  const double distance2 = std::max(local_x * local_x + local_y * local_y, 1e-6);
  const double curvature = 2.0 * local_y / distance2;
  const double linear_mps = -params_.backup_speed_mps;
  return {{linear_mps, linear_mps * curvature}, false};
}

/**
 * R6: sol ve sag tekere sirayla darbe verir; her darbede olculen donus o tekerin cekisini
 * gosterir. Cikis evresinde donus tepkisi buyuk olan (cekisli) tekerle yay cizilir.
 */
PrimitiveCommand StuckLadder::computeWheelTest(const LadderInput & input)
{
  const auto phase = agv_nav_core::selectWheelTestPhase(elapsed_s_, params_.primitive);
  const double response_rad = std::abs(input.yaw_rate_rad_s) * input.dt_s;
  if (phase == agv_nav_core::WheelTestPhase::LEFT_PULSE) {
    left_response_rad_ += response_rad;
  } else if (phase == agv_nav_core::WheelTestPhase::RIGHT_PULSE) {
    right_response_rad_ += response_rad;
  }
  return agv_nav_core::computeWheelTestCommand(
    elapsed_s_, params_.primitive, left_response_rad_ >= right_response_rad_);
}

/** R0 ve R3 hazirlik basamaklaridir: yer degistirme beklenmez, kurtulma saymaz. */
bool StuckLadder::isPreparationStep() const
{
  const Primitive primitive = ladder_[step_index_];
  return primitive == Primitive::R0_STOP || primitive == Primitive::R3_WIGGLE;
}

/** Merdiveni sonlandirir ve sifir komutlu bitis adimini dondurur. */
LadderStep StuckLadder::finish(bool freed, const std::string & message)
{
  is_finished_ = true;
  LadderStep step;
  step.primitive = ladder_[std::min(step_index_, ladder_.size() - 1)];
  step.attempt = attempt_;
  step.distance_m = max_distance_m_;
  step.turned_rad = turned_rad_;
  step.is_finished = true;
  step.freed = freed;
  step.message = message;
  return step;
}

}  // namespace agv_recovery
