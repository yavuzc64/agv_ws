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

#ifndef AGV_COLLISION_MONITOR__COLLISION_MONITOR_NODE_HPP_
#define AGV_COLLISION_MONITOR__COLLISION_MONITOR_NODE_HPP_

#include <memory>
#include <string>

#include "agv_collision_monitor/monitor_logic.hpp"
#include "agv_collision_monitor/point_source.hpp"
#include "agv_nav_msgs/msg/field_mode.hpp"
#include "agv_nav_msgs/msg/monitor_state.hpp"
#include "agv_nav_msgs/srv/set_monitor_profile.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace agv_collision_monitor
{

/**
 * Otonom hiz komutunu lidar noktalarina gore olcekleyen lifecycle dugum (tasarim 5).
 * nav profilinde /cmd_vel_nav, recovery profilinde /cmd_vel_recovery dinlenir; cikis
 * /cmd_vel_auto twist_mux'a gider. Guvenlik fonksiyonu degildir: amac PLC motor gucunu
 * kesmeden once yumusak yavaslamak ve durmaktir.
 */
class CollisionMonitorNode : public nav2_util::LifecycleNode
{
public:
  explicit CollisionMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  /** Zaman damgasiyla saklanan son hiz komutu. */
  struct StampedTwist
  {
    agv_nav_core::Twist2D twist;  /**< Komut. */
    rclcpp::Time stamp;           /**< Alindigi an. */
    bool is_received{false};      /**< Hic komut geldi mi. */
  };

  void declareParameters();
  MonitorParams readMonitorParams();
  void createInterfaces();
  void onTimer();
  agv_nav_core::Twist2D selectCommand(const rclcpp::Time & now) const;
  void publishOutputs(
    const MonitorOutput & output, const std::string & fault_reason, const rclcpp::Time & now);
  void publishFootprint(const rclcpp::Time & now);
  void onSetProfile(
    const std::shared_ptr<agv_nav_msgs::srv::SetMonitorProfile::Request> request,
    std::shared_ptr<agv_nav_msgs::srv::SetMonitorProfile::Response> response);

  std::unique_ptr<MonitorLogic> logic_;              /**< ROS'suz monitor mantigi. */
  std::unique_ptr<PointSource> point_source_;        /**< Engel noktasi kaynagi. */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;       /**< TF tamponu. */
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  /**< TF dinleyicisi. */
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_cmd_sub_;       /**< nav. */
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr recovery_cmd_sub_;  /**< recovery. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;  /**< Olculen hiz. */
  rclcpp::Subscription<agv_nav_msgs::msg::FieldMode>::SharedPtr field_mode_sub_;  /**< Alan modu. */
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<agv_nav_msgs::msg::MonitorState>::SharedPtr state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
    polygon_pub_;
  rclcpp::Service<agv_nav_msgs::srv::SetMonitorProfile>::SharedPtr profile_service_;
  rclcpp::TimerBase::SharedPtr timer_;               /**< Kontrol dongusu. */
  StampedTwist nav_command_;                         /**< Son /cmd_vel_nav. */
  StampedTwist recovery_command_;                    /**< Son /cmd_vel_recovery. */
  agv_nav_core::Twist2D measured_twist_;             /**< Son olculen hiz. */
  Profile profile_{Profile::NAV};                    /**< Gecerli profil. */
  FieldMode field_mode_{FieldMode::NORMAL};          /**< PLC'nin onayladigi alan modu. */
  double field_linear_cap_mps_{0.0};                 /**< Moda gore hiz tavani [m/s]. */
  bool has_field_mode_{false};                       /**< Alan modu bilgisi geldi mi. */
  bool is_wide_field_{false};                        /**< Genis alan isteniyor ya da acik. */
  std::string base_frame_;                           /**< Govde cercevesi. */
  double control_period_s_{0.05};                    /**< Kontrol periyodu [s]. */
  double cmd_timeout_s_{0.5};                        /**< Komut zaman asimi [s]. */
};

}  // namespace agv_collision_monitor

#endif  // AGV_COLLISION_MONITOR__COLLISION_MONITOR_NODE_HPP_
