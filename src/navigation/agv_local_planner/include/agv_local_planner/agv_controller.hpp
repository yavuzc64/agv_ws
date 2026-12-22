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

#ifndef AGV_LOCAL_PLANNER__AGV_CONTROLLER_HPP_
#define AGV_LOCAL_PLANNER__AGV_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <atomic>
#include <string>
#include <vector>

#include "agv_local_planner/planner_params.hpp"
#include "agv_local_planner/stall_guard.hpp"
#include "agv_local_planner/zone_map.hpp"
#include "agv_nav_core/path_handler.hpp"
#include "agv_nav_core/speed_envelope.hpp"
#include "agv_nav_core/tracking_fsm.hpp"
#include "agv_nav_core/types.hpp"
#include "agv_nav_msgs/msg/field_mode.hpp"
#include "agv_nav_msgs/msg/planner_debug.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"

namespace agv_local_planner
{

/**
 * AGV yerel planlayicisi: controller_server icinde calisan nav2_core::Controller eklentisi.
 * Adaptive pure pursuit (direksiyon), fren zarfi (hiz), karekok profilli pivot ve durum
 * makinesini agv_nav_core'dan kullanir; bu sinif yalniz Nav2 baglantisini yapar (tasarim 4).
 * Ayni sinif iki profille yuklenir: FollowPath ve ElevatorApproach.
 */
class AgvController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf_buffer,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  /** Bir kontrol adiminda hesaplanan ara degerler. */
  struct StepContext
  {
    agv_nav_core::Pose2D robot;             /**< Robot pozu, plan cercevesinde. */
    agv_nav_core::Pose2D costmap_pose;      /**< Robot pozu, costmap cercevesinde. */
    agv_nav_core::Twist2D measured;         /**< Olculen hiz. */
    std::vector<agv_nav_core::PathSample> horizon;  /**< Ufuktaki yol, robot cercevesinde. */
    agv_nav_core::Point2D lookahead;        /**< Lookahead noktasi, robot cercevesinde. */
    double curvature_per_m{0.0};            /**< Lookahead yayinin egriligi [1/m]. */
    double heading_error_rad{0.0};          /**< Lookahead noktasina bakis acisi [rad]. */
    double goal_distance_m{0.0};            /**< Hedefe kus ucusu uzaklik [m]. */
  };

  StepContext buildContext(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity);
  agv_nav_core::Pose2D transformToPlanFrame(const geometry_msgs::msg::PoseStamped & pose) const;
  bool isGoalPositionReached(double distance_m, double tolerance_m);
  double readGoalTolerance(nav2_core::GoalChecker * goal_checker) const;
  agv_nav_core::SpeedDecision decideTrackSpeed(const StepContext & context) const;
  void appendZoneConstraints(
    const StepContext & context, std::vector<agv_nav_core::SpeedConstraint> & constraints) const;
  void appendObstacleConstraint(
    const StepContext & context, std::vector<agv_nav_core::SpeedConstraint> & constraints) const;
  agv_nav_core::Twist2D shapeCommand(
    agv_nav_core::TrackingState state, const StepContext & context,
    const agv_nav_core::SpeedDecision & decision) const;
  agv_nav_core::Twist2D guardAgainstCostmap(
    const agv_nav_core::Twist2D & command, const StepContext & context);
  void checkStall(const agv_nav_core::Twist2D & command, const StepContext & context);
  std::string describeBlockage(const agv_nav_core::Pose2D & costmap_pose) const;
  bool isArcBlocked(
    const agv_nav_core::Twist2D & command, const agv_nav_core::Pose2D & costmap_pose) const;
  void updatePivotDirection(agv_nav_core::TrackingState state, const StepContext & context);
  double selectPivotError(double heading_error_rad) const;
  void publishDebug(
    agv_nav_core::TrackingState state, const StepContext & context,
    const agv_nav_core::SpeedDecision & decision, const agv_nav_core::Twist2D & command);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;   /**< controller_server dugumu. */
  std::string name_;                                /**< Eklenti (profil) adi. */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;      /**< TF tamponu. */
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;  /**< Local costmap. */
  rclcpp::Logger logger_{rclcpp::get_logger("agv_local_planner")};  /**< Gunluk. */
  rclcpp::Clock::SharedPtr clock_;                  /**< Dugum saati. */
  PlannerParams params_;                            /**< Profil ayarlari. */
  std::unique_ptr<ZoneMap> zone_map_;               /**< Hiz maskesi okuyucusu. */
  std::unique_ptr<agv_nav_core::TrackingFsm> fsm_;  /**< Takip durum makinesi. */
  agv_nav_core::PathHandler path_handler_;          /**< Yol ve ilerleme. */
  rclcpp_lifecycle::LifecyclePublisher<agv_nav_msgs::msg::PlannerDebug>::SharedPtr debug_pub_;
  std::mutex mutex_;                                /**< Plan, hiz siniri ve adim korumasi. */
  std::string plan_frame_;                          /**< Yolun cercevesi (map). */
  agv_nav_core::Twist2D last_command_;              /**< Son yayinlanan komut. */
  double zone_limit_mps_{0.0};                      /**< setSpeedLimit'ten gelen sinir [m/s]. */
  /** Alan moduna gore hiz tavani [m/s]; manager mesajiyla guncellenir, baslangicta v_max. */
  std::atomic<double> field_cap_mps_{0.0};
  rclcpp::Subscription<agv_nav_msgs::msg::FieldMode>::SharedPtr field_mode_sub_;  /**< Alan modu. */
  double control_period_s_{0.05};                   /**< Kontrol periyodu [s]. */
  StallGuard stall_guard_;                          /**< Sessiz kilit denetimi. */
  bool is_command_blocked_{false};                  /**< Son komut costmap yuzunden kesildi. */
  bool needs_reset_{true};                          /**< Yeni yolda durum sifirlanacak. */
  double pivot_stall_elapsed_s_{0.0};               /**< Pivota ragmen donmeme suresi [s]. */
  /** Zorlanan pivot yonu: 0 kisa yol, +1 sola, -1 saga (uzun yol). */
  double pivot_direction_{0.0};
  double closest_goal_m_{0.0};       /**< Bu hedefte en yakin uzaklik [m]. */
  int pivot_flip_count_{0};                         /**< Bu hedefte pivot yon degisimi sayisi. */
  double remaining_at_flip_m_{0.0};                 /**< Son yon degisiminde kalan yol [m]. */
};

}  // namespace agv_local_planner

#endif  // AGV_LOCAL_PLANNER__AGV_CONTROLLER_HPP_
