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

#include "agv_local_planner/agv_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>

#include "agv_local_planner/costmap_guard.hpp"
#include "agv_nav_core/geometry.hpp"
#include "agv_nav_core/pivot_controller.hpp"
#include "agv_nav_core/pure_pursuit.hpp"
#include "agv_nav_core/slew_limiter.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace agv_local_planner
{

namespace
{

using agv_nav_core::LimitSource;
using agv_nav_core::Point2D;
using agv_nav_core::Pose2D;
using agv_nav_core::SpeedConstraint;
using agv_nav_core::SpeedDecision;
using agv_nav_core::TrackingState;
using agv_nav_core::Twist2D;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kSameGoalTolerance_m = 0.01;
constexpr double kMotionEpsilon = 1e-4;
/** Tikanma aciklamasinda en yakin olumcul hucrenin arandigi yaricap [m]. */
constexpr double kBlockageSearch_m = 0.8;

/** Quaternion'dan z ekseni etrafindaki donmeyi (yaw) cikarir [rad]. */
double extractYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

/** Pose mesajini duzlem pozuna cevirir. */
Pose2D toPose2D(const geometry_msgs::msg::Pose & pose)
{
  return {pose.position.x, pose.position.y, extractYaw(pose.orientation)};
}

/** Robot cercevesindeki noktayi, verilen robot pozunun cercevesine (dunya) tasir. */
Point2D transformToWorld(const Pose2D & robot, const Point2D & local)
{
  const double cos_yaw = std::cos(robot.yaw_rad);
  const double sin_yaw = std::sin(robot.yaw_rad);
  return {robot.x_m + cos_yaw * local.x_m - sin_yaw * local.y_m,
    robot.y_m + sin_yaw * local.x_m + cos_yaw * local.y_m};
}

}  // namespace

/** Parametreleri okur, hiz maskesi okuyucusunu, durum makinesini ve debug yayinini kurar. */
void AgvController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf_buffer,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("controller_server dugumune ulasilamadi");
  }
  node_ = parent;
  name_ = std::move(name);
  tf_buffer_ = std::move(tf_buffer);
  costmap_ros_ = std::move(costmap_ros);
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  params_ = loadPlannerParams(*node, name_);
  double controller_frequency_hz = 20.0;
  node->get_parameter("controller_frequency", controller_frequency_hz);
  control_period_s_ = 1.0 / controller_frequency_hz;
  zone_limit_mps_ = kInfinity;
  fsm_ = std::make_unique<agv_nav_core::TrackingFsm>(params_.tracking);
  stall_guard_ = StallGuard(
    {params_.blocked_timeout_s, params_.idle_timeout_s, params_.progress_distance_m,
      params_.progress_angle_rad});
  if (params_.use_zone_lookahead) {
    zone_map_ = std::make_unique<ZoneMap>(
      *node, params_.speed_mask_topic, params_.speed_filter_info_topic);
  }
  debug_pub_ = node->create_publisher<agv_nav_msgs::msg::PlannerDebug>(params_.debug_topic, 10);
  field_cap_mps_ = params_.max_linear_mps;
  field_mode_sub_ = node->create_subscription<agv_nav_msgs::msg::FieldMode>(
    params_.field_mode_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](agv_nav_msgs::msg::FieldMode::ConstSharedPtr message) {
      // Pivot modunda tavan 0'dir ve dogrusal hiz zaten istenmez; son gecerli tavan korunur.
      if (message->linear_cap > 0.0F) {
        field_cap_mps_ = std::min<double>(message->linear_cap, params_.max_linear_wide_mps);
      }
    });
  RCLCPP_INFO(
    logger_, "%s: v_max %.2f m/s, pivot %s, geri surus %s", name_.c_str(),
    params_.max_linear_mps, params_.tracking.allow_pivot ? "acik" : "kapali",
    params_.drive_reverse ? "acik" : "kapali");
}

/** Yayini, maske okuyucusunu ve durum makinesini birakir. */
void AgvController::cleanup()
{
  debug_pub_.reset();
  field_mode_sub_.reset();
  zone_map_.reset();
  fsm_.reset();
}

/** Debug yayinini acar. */
void AgvController::activate()
{
  debug_pub_->on_activate();
}

/** Debug yayinini kapatir. */
void AgvController::deactivate()
{
  debug_pub_->on_deactivate();
}

/**
 * Yeni yolu saklar. Hedef degismediyse (yeniden plan) takip durumu korunur; hedef yeniyse
 * durum makinesi ilk adimda yon hatasina gore sifirlanir (tasarim 4.9).
 */
void AgvController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Pose2D> poses;
  poses.reserve(path.poses.size());
  for (const auto & stamped : path.poses) {
    poses.push_back(toPose2D(stamped.pose));
  }
  const Pose2D previous_goal = path_handler_.goal();
  const bool had_path = !path_handler_.isEmpty();
  path_handler_.setPath(poses);
  plan_frame_ = path.header.frame_id;
  const Pose2D goal = path_handler_.goal();
  const bool is_same_goal = had_path && agv_nav_core::distanceBetween(
    {previous_goal.x_m, previous_goal.y_m}, {goal.x_m, goal.y_m}) < kSameGoalTolerance_m;
  const bool is_tracking = fsm_ && fsm_->state() == TrackingState::TRACK;
  needs_reset_ = !(is_same_goal && is_tracking);
  stall_guard_.reset();
}

/** Speed filter'in robotun bulundugu hucre icin yayinladigi siniri saklar (tasarim 4.4.1). */
void AgvController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    zone_limit_mps_ = kInfinity;
  } else {
    zone_limit_mps_ = percentage ? params_.max_linear_mps * speed_limit / 100.0 : speed_limit;
  }
}

/**
 * Bir kontrol adimi: durumu gunceller, duruma gore komutu uretir, ivme ve teker sinirlarini
 * uygular ve komutu costmap'e karsi dener. Yol bos, TF yok, pivot hizalanamadi ya da yol
 * blocked_timeout boyunca tikali ise nav2_core istisnasi firlatir.
 */
geometry_msgs::msg::TwistStamped AgvController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (path_handler_.isEmpty()) {
    throw nav2_core::InvalidPath("yol bos");
  }
  const StepContext context = buildContext(pose, velocity);
  if (needs_reset_) {
    fsm_->reset(context.heading_error_rad);
    last_command_ = context.measured;
    needs_reset_ = false;
    pivot_flip_count_ = 0;
    closest_goal_m_ = std::numeric_limits<double>::infinity();
  }
  const bool is_stopped =
    std::abs(context.measured.linear_mps) < params_.stopped_linear_mps &&
    std::abs(context.measured.angular_rad_s) < params_.stopped_angular_rad_s;
  const TrackingState state = fsm_->update(
    {context.heading_error_rad, is_stopped,
      isGoalPositionReached(context.goal_distance_m, readGoalTolerance(goal_checker)),
      control_period_s_});
  if (fsm_->hasPivotFailed()) {
    throw nav2_core::FailedToMakeProgress("pivot yola hizalanamadi");
  }
  updatePivotDirection(state, context);
  const SpeedDecision decision =
    state == TrackingState::TRACK ? decideTrackSpeed(context) : SpeedDecision{};
  Twist2D command = shapeCommand(state, context, decision);
  command = guardAgainstCostmap(command, context);
  last_command_ = command;
  publishDebug(state, context, decision, command);
  checkStall(command, context);

  geometry_msgs::msg::TwistStamped message;
  message.header.stamp = clock_->now();
  message.header.frame_id = costmap_ros_->getBaseFrameID();
  message.twist.linear.x = command.linear_mps;
  message.twist.angular.z = command.angular_rad_s;
  return message;
}

/** Robot pozunu plan cercevesine cevirir; adimin yol, lookahead ve hedef degerlerini cikarir. */
AgvController::StepContext AgvController::buildContext(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity)
{
  StepContext context;
  context.costmap_pose = toPose2D(pose.pose);
  context.robot = transformToPlanFrame(pose);
  context.measured = {velocity.linear.x, velocity.angular.z};
  path_handler_.updateClosestIndex(
    {context.robot.x_m, context.robot.y_m}, params_.search_window_m);
  context.horizon = path_handler_.buildHorizon(context.robot, params_.envelope_horizon_m);
  const double lookahead_m = agv_nav_core::computeLookaheadDistance(
    context.measured.linear_mps, params_.lookahead_time_s, params_.lookahead_min_m,
    params_.lookahead_max_m);
  context.lookahead = agv_nav_core::findLookaheadPoint(context.horizon, lookahead_m);
  context.curvature_per_m = agv_nav_core::computeCurvature(context.lookahead);
  const Pose2D goal = path_handler_.goal();
  context.goal_distance_m = agv_nav_core::distanceBetween(
    {context.robot.x_m, context.robot.y_m}, {goal.x_m, goal.y_m});
  // Hedefe lookahead'den yakinken lookahead noktasi robotun dibindedir ve bakis acisi
  // gurultuludur; bu bolgede yon hatasi pivot baslatmasin diye sifir sayilir.
  context.heading_error_rad = context.goal_distance_m < params_.lookahead_min_m ?
    0.0 : agv_nav_core::computeHeadingError(context.lookahead, params_.drive_reverse);
  return context;
}

/** Costmap cercevesindeki robot pozunu yolun cercevesine cevirir; TF yoksa istisna firlatir. */
Pose2D AgvController::transformToPlanFrame(const geometry_msgs::msg::PoseStamped & pose) const
{
  if (plan_frame_.empty() || plan_frame_ == pose.header.frame_id) {
    return toPose2D(pose.pose);
  }
  geometry_msgs::msg::PoseStamped transformed;
  if (!nav2_util::transformPoseInTargetFrame(
      pose, transformed, *tf_buffer_, plan_frame_, params_.transform_tolerance_s))
  {
    throw nav2_core::ControllerTFError("robot pozu yol cercevesine cevrilemedi");
  }
  return toPose2D(transformed.pose);
}

/** Hedefte frene gecilecek kadar yaklasildi mi. */
bool AgvController::isGoalPositionReached(double distance_m, double tolerance_m)
{
  // Tolerans sinirinda durulursa Nav2 konumu onaylamayabiliyor ve hedef donusu cikissiz kaliyor
  // (saha 2026-12-04): sinirin icine goal_enter_margin kadar girilir. En yakin nokta gecildiyse
  // beklenmez.
  closest_goal_m_ = std::min(closest_goal_m_, distance_m);
  return distance_m < tolerance_m - params_.goal_enter_margin_m ||
         (distance_m < tolerance_m && distance_m > closest_goal_m_ + 0.01);
}

/** Hedef xy toleransini hedef denetleyiciden okur; alinamazsa parametreyi kullanir [m]. */
double AgvController::readGoalTolerance(nav2_core::GoalChecker * goal_checker) const
{
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist velocity_tolerance;
  if (goal_checker && goal_checker->getTolerances(pose_tolerance, velocity_tolerance) &&
    pose_tolerance.position.x > 0.0 && std::isfinite(pose_tolerance.position.x))
  {
    return pose_tolerance.position.x;
  }
  return params_.goal_tolerance_m;
}

/**
 * Izleme hizini "en kucugu al" kuraliyla secer: azami hiz, bolge siniri, egrilik siniri ve
 * fren zarfi (hedef, ilerideki yavas bolgeler, yol ustundeki engel). Tasarim 4.4 ve 4.5.
 */
SpeedDecision AgvController::decideTrackSpeed(const StepContext & context) const
{
  std::vector<SpeedConstraint> constraints;
  constraints.push_back({path_handler_.remainingLength(), 0.0, 0.0, LimitSource::GOAL});
  appendZoneConstraints(context, constraints);
  appendObstacleConstraint(context, constraints);
  SpeedDecision envelope =
    agv_nav_core::computeBrakeEnvelope(constraints, params_.limits.linear_decel_mps2);
  if (envelope.source == LimitSource::GOAL) {
    envelope.speed_mps = std::max(envelope.speed_mps, params_.approach_min_mps);
  }
  const double curvature_limit_mps = agv_nav_core::computeCurvatureSpeedLimit(
    context.curvature_per_m, params_.max_lateral_accel_mps2, params_.max_angular_rad_s);
  return agv_nav_core::selectLowestSpeed(
    {{field_cap_mps_.load(), LimitSource::MAX_SPEED},
      {zone_limit_mps_, LimitSource::SPEED_ZONE},
      {curvature_limit_mps, LimitSource::CURVATURE},
      envelope});
}

/** Ufuktaki yol noktalarinin hiz maskesindeki sinirlarini fren zarfina ekler. */
void AgvController::appendZoneConstraints(
  const StepContext & context, std::vector<SpeedConstraint> & constraints) const
{
  if (!zone_map_) {
    return;
  }
  const std::vector<Pose2D> & path = path_handler_.path();
  for (const agv_nav_core::PathSample & sample : context.horizon) {
    const double limit_mps = zone_map_->speedLimitAt(
      path[sample.index].x_m, path[sample.index].y_m, params_.max_linear_mps);
    if (std::isfinite(limit_mps)) {
      constraints.push_back({sample.distance_m, limit_mps, 0.0, LimitSource::SPEED_ZONE});
    }
  }
}

/**
 * Yol uzerinde ilk olumcul (keepout) noktayi sifir hiz siniri olarak ekler; local costmap'te
 * statik harita yok.
 */
void AgvController::appendObstacleConstraint(
  const StepContext & context, std::vector<SpeedConstraint> & constraints) const
{
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
  for (const agv_nav_core::PathSample & sample : context.horizon) {
    const Point2D world = transformToWorld(context.costmap_pose, sample.position);
    unsigned int cell_x = 0;
    unsigned int cell_y = 0;
    if (!costmap->worldToMap(world.x_m, world.y_m, cell_x, cell_y)) {
      continue;
    }
    const unsigned char cost = costmap->getCost(cell_x, cell_y);
    if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
      cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
      constraints.push_back(
        {sample.distance_m, 0.0, params_.stop_margin_m, LimitSource::BRAKE_ENVELOPE});
      return;
    }
  }
}

/**
 * Duruma gore hedef komutu uretir ve ivme ile teker sinirlarini uygular. Izleme ve fren
 * durumlarinda once dogrusal hiz sinirlanir, donme hizi o hizdan omega = v kappa ile bulunur;
 * boylece hizlanirken ve yavaslarken robot lookahead yayinda kalir.
 */
Twist2D AgvController::shapeCommand(
  TrackingState state, const StepContext & context, const SpeedDecision & decision) const
{
  Twist2D target;
  const Pose2D goal = path_handler_.goal();
  switch (state) {
    case TrackingState::ROTATE_TO_PATH:
      target.angular_rad_s = agv_nav_core::computePivotRate(
        selectPivotError(context.heading_error_rad), params_.pivot);
      break;
    case TrackingState::ROTATE_TO_GOAL:
      target.angular_rad_s = agv_nav_core::computePivotRate(
        selectPivotError(agv_nav_core::normalizeAngle(goal.yaw_rad - context.robot.yaw_rad)),
        params_.pivot);
      break;
    case TrackingState::TRACK:
      target.linear_mps = params_.drive_reverse ? -decision.speed_mps : decision.speed_mps;
      break;
    case TrackingState::SETTLE:
    case TrackingState::BRAKE:
    case TrackingState::BRAKE_GOAL:
      break;
  }
  const bool follows_arc = state == TrackingState::TRACK || state == TrackingState::BRAKE ||
    state == TrackingState::BRAKE_GOAL;
  if (follows_arc) {
    const Twist2D linear_step = agv_nav_core::limitAcceleration(
      {target.linear_mps, last_command_.angular_rad_s}, last_command_, params_.limits,
      control_period_s_);
    target.angular_rad_s = linear_step.linear_mps * context.curvature_per_m;
  }
  const Twist2D limited = agv_nav_core::limitAcceleration(
    target, last_command_, params_.limits, control_period_s_);
  return agv_nav_core::saturateWheelSpeeds(limited, params_.limits);
}

/** Komutu local costmap'e karsi dener (tasarim 4.8); yay tikaliysa komut sifirlanir. */
Twist2D AgvController::guardAgainstCostmap(const Twist2D & command, const StepContext & context)
{
  const bool is_moving = std::abs(command.linear_mps) > kMotionEpsilon ||
    std::abs(command.angular_rad_s) > kMotionEpsilon;
  is_command_blocked_ = is_moving && isArcBlocked(command, context.costmap_pose);
  return is_command_blocked_ ? Twist2D{} : command;
}

/**
 * Sessiz kilidi onler: robot ilerlemeden yol tikali kalirsa ya da komut uretilmezse action
 * hatayla biter. NoValidControl controller_server'da failure_tolerance icinde yutulur;
 * FailedToMakeProgress action'i bitirir (105) ve agv_manager bunu sagliksiz durum sayar.
 */
void AgvController::checkStall(const Twist2D & command, const StepContext & context)
{
  const bool is_zero = std::abs(command.linear_mps) <= kMotionEpsilon &&
    std::abs(command.angular_rad_s) <= kMotionEpsilon;
  const StallReason reason = stall_guard_.update(
    context.costmap_pose, is_command_blocked_, is_zero, control_period_s_);
  if (reason == StallReason::NONE) {
    return;
  }
  const std::string cause = reason == StallReason::BLOCKED ?
    "yol tikali: footprint olumcul hucreye giriyor" : "kilit: controller komut uretemiyor";
  const std::string text = cause + "; " + describeBlockage(context.costmap_pose);
  RCLCPP_ERROR(logger_, "%s: %s", name_.c_str(), text.c_str());
  throw nav2_core::FailedToMakeProgress(text);
}

/** Saha teshisi: robot pozu ve govde cercevesinde en yakin olumcul hucre. */
std::string AgvController::describeBlockage(const Pose2D & costmap_pose) const
{
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
  const double resolution_m = costmap->getResolution();
  const int reach = static_cast<int>(kBlockageSearch_m / resolution_m);
  double best_m = kInfinity;
  Point2D best_world;
  for (int row = -reach; row <= reach; ++row) {
    for (int column = -reach; column <= reach; ++column) {
      const Point2D world{costmap_pose.x_m + column * resolution_m,
        costmap_pose.y_m + row * resolution_m};
      unsigned int cell_x = 0;
      unsigned int cell_y = 0;
      const double distance_m = std::hypot(column, row) * resolution_m;
      if (distance_m < best_m && costmap->worldToMap(world.x_m, world.y_m, cell_x, cell_y) &&
        costmap->getCost(cell_x, cell_y) == nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        best_m = distance_m;
        best_world = world;
      }
    }
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(2) << "poz (" << costmap_pose.x_m << ", " <<
    costmap_pose.y_m << ", " << costmap_pose.yaw_rad << " rad) " <<
    costmap_ros_->getGlobalFrameID() << ", olumcul hucre ";
  if (!std::isfinite(best_m)) {
    text << kBlockageSearch_m << " m icinde yok";
    return text.str();
  }
  const double dx = best_world.x_m - costmap_pose.x_m;
  const double dy = best_world.y_m - costmap_pose.y_m;
  const double cos_yaw = std::cos(costmap_pose.yaw_rad);
  const double sin_yaw = std::sin(costmap_pose.yaw_rad);
  text << "govdede x=" << cos_yaw * dx + sin_yaw * dy << " y=" << -sin_yaw * dx + cos_yaw * dy;
  return text.str();
}

/** Komutla collision_sim_time boyunca izlenecek yayda footprint olumcul hucreye giriyor mu. */
bool AgvController::isArcBlocked(const Twist2D & command, const Pose2D & costmap_pose) const
{
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
  const ArcCheckParams check{
    params_.collision_sim_time_s, params_.collision_sim_steps, params_.escape_from_lethal};
  return isArcBlockedOnCostmap(
    costmap, costmap_ros_->getRobotFootprint(), costmap_pose, command, check);
}

/**
 * Pivot komut edildigi halde robot donmuyorsa (ornek: monitor o yondeki donusu bir engel
 * yuzunden kesiyor) pivot_stall_time sonra donus yonunu degistirir; robot nokta donuslu
 * oldugundan hedef yone uzun yoldan da donebilir. Pivot durumundan cikinca kisa yola donulur.
 * Bir hedefte, arada boxed_in_reset_distance kadar ilerlemeden boxed_in_flips kez yon
 * degisirse robot iki engel arasinda kalmistir: "BOXED_IN" istisnasi firlatilir.
 */
void AgvController::updatePivotDirection(TrackingState state, const StepContext & context)
{
  const bool is_pivoting =
    state == TrackingState::ROTATE_TO_PATH || state == TrackingState::ROTATE_TO_GOAL;
  if (!is_pivoting) {
    pivot_direction_ = 0.0;
    pivot_stall_elapsed_s_ = 0.0;
    return;
  }
  const bool is_commanding_turn = std::abs(last_command_.angular_rad_s) >=
    params_.pivot.min_rate_rad_s;
  const bool is_turning = std::abs(context.measured.angular_rad_s) >= params_.stopped_angular_rad_s;
  pivot_stall_elapsed_s_ =
    is_commanding_turn && !is_turning ? pivot_stall_elapsed_s_ + control_period_s_ : 0.0;
  if (pivot_stall_elapsed_s_ < params_.pivot_stall_time_s) {
    return;
  }
  pivot_stall_elapsed_s_ = 0.0;
  const double remaining_m = path_handler_.remainingLength();
  if (pivot_flip_count_ > 0 &&
    remaining_at_flip_m_ - remaining_m > params_.boxed_in_reset_distance_m)
  {
    pivot_flip_count_ = 0;
  }
  ++pivot_flip_count_;
  remaining_at_flip_m_ = remaining_m;
  if (params_.boxed_in_flips > 0 && pivot_flip_count_ >= params_.boxed_in_flips) {
    // Iki yonde de donus kesiliyor: robot iki engel arasinda salinir. Izleme burada biter.
    // ControllerTimedOut secildi: controller_server NoValidControl'u failure_tolerance boyunca
    // yutar ve Jazzy'de sonucun error_msg alanini doldurmaz. agv_manager kose kilidini sonuc
    // kodundan (CONTROLLER_TIMED_OUT, 107) tanir ve donus kurtarmasi baslatir.
    pivot_flip_count_ = 0;
    throw nav2_core::ControllerTimedOut("BOXED_IN: pivot iki yonde de engelleniyor");
  }
  const double current_direction = last_command_.angular_rad_s > 0.0 ? 1.0 : -1.0;
  pivot_direction_ = -current_direction;
  RCLCPP_WARN(
    logger_, "%s: pivot donmuyor, yon degistiriliyor (%s)", name_.c_str(),
    pivot_direction_ > 0.0 ? "sola" : "saga");
}

/** Zorlanan yon varsa hatayi o yonden (gerekirse 2 pi ekleyerek uzun yoldan) ifade eder. */
double AgvController::selectPivotError(double heading_error_rad) const
{
  if (pivot_direction_ == 0.0 || heading_error_rad * pivot_direction_ >= 0.0) {
    return heading_error_rad;
  }
  return heading_error_rad + pivot_direction_ * 2.0 * M_PI;
}

/** Durumu, hizi belirleyen siniri ve lookahead noktasini saha ayari icin yayinlar. */
void AgvController::publishDebug(
  TrackingState state, const StepContext & context, const SpeedDecision & decision,
  const Twist2D & command)
{
  agv_nav_msgs::msg::PlannerDebug debug;
  debug.header.stamp = clock_->now();
  debug.header.frame_id = costmap_ros_->getGlobalFrameID();
  debug.state = static_cast<uint8_t>(state);
  debug.limit_source = static_cast<uint8_t>(decision.source);
  debug.linear_mps = static_cast<float>(command.linear_mps);
  debug.angular_rad_s = static_cast<float>(command.angular_rad_s);
  debug.curvature = static_cast<float>(context.curvature_per_m);
  debug.speed_limit_mps = std::isfinite(zone_limit_mps_) ?
    static_cast<float>(zone_limit_mps_) : std::numeric_limits<float>::quiet_NaN();
  const Point2D lookahead_world = transformToWorld(context.costmap_pose, context.lookahead);
  debug.lookahead_point.x = lookahead_world.x_m;
  debug.lookahead_point.y = lookahead_world.y_m;
  debug_pub_->publish(debug);
}

}  // namespace agv_local_planner

PLUGINLIB_EXPORT_CLASS(agv_local_planner::AgvController, nav2_core::Controller)
