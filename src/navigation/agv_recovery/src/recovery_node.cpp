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

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "agv_nav_core/geometry.hpp"
#include "agv_nav_core/scan_conversion.hpp"
#include "agv_nav_msgs/action/recover.hpp"
#include "agv_recovery/turn_around.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace agv_recovery
{

using Recover = agv_nav_msgs::action::Recover;
using GoalHandle = rclcpp_action::ServerGoalHandle<Recover>;
using nav2_util::CallbackReturn;

namespace
{
constexpr double kDegreesToRad = M_PI / 180.0;
}  // namespace

/**
 * Kurtarma manevralarini /agv_recovery/recover action'i olarak sunan lifecycle dugum. Komutlar
 * /cmd_vel_recovery'ye gider; agv_manager manevradan once agv_collision_monitor'u kurtarma
 * profiline (sekizgen govde, PLC seviyesine yakin paylar) alir. Su an yazili manevra: iki
 * engel arasinda kalinca yerinde donus (REASON_BOXED_IN). Takilma merdiveni (REASON_STUCK)
 * henuz yazilmadi; o istek basarisiz doner.
 */
class RecoveryNode : public nav2_util::LifecycleNode
{
public:
  /** Dugumu kurar ve parametreleri tanimlar. */
  explicit RecoveryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : nav2_util::LifecycleNode("agv_recovery", "", options)
  {
    declareParameters();
  }

protected:
  /** Parametreleri okur; abonelikleri, yayini ve action sunucusunu kurar. */
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    const double length_m = get_parameter("body_length").as_double();
    const double width_m = get_parameter("body_width").as_double();
    if (length_m <= 0.0 || width_m <= 0.0) {
      RCLCPP_ERROR(get_logger(), "body_length ve body_width verilmeli (robot.yaml, launch)");
      return CallbackReturn::FAILURE;
    }
    readManeuverParams(length_m, width_m);
    base_frame_ = get_parameter("base_frame").as_string();
    period_s_ = 1.0 / get_parameter("control_rate").as_double();
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      get_parameter("scan_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {last_scan_ = scan;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odom_topic").as_string(), rclcpp::QoS(5),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {last_odom_ = odom;});
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("cmd_vel_out_topic").as_string(), rclcpp::QoS(1).reliable());
    action_server_ = rclcpp_action::create_server<Recover>(
      get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
      get_node_waitables_interface(), get_parameter("action_name").as_string(),
      std::bind(&RecoveryNode::onGoal, this, std::placeholders::_1, std::placeholders::_2),
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> handle) {pending_goal_ = handle;});
    return CallbackReturn::SUCCESS;
  }

  /** Yayini acar, kontrol dongusunu baslatir ve lifecycle yoneticisine baglanir. */
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    cmd_pub_->on_activate();
    is_active_ = true;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period_s_), std::bind(&RecoveryNode::onTimer, this));
    createBond();
    return CallbackReturn::SUCCESS;
  }

  /** Suren manevrayi keser, sifir komut yayinlar ve dongüyu durdurur. */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    is_active_ = false;
    finishGoal(false, "dugum devre disi birakildi", true);
    timer_.reset();
    cmd_pub_->on_deactivate();
    destroyBond();
    return CallbackReturn::SUCCESS;
  }

  /** Tum arayuzleri birakir. */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    action_server_.reset();
    scan_sub_.reset();
    odom_sub_.reset();
    cmd_pub_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    turn_around_.reset();
    return CallbackReturn::SUCCESS;
  }

  /** Kapanista yapilacak ek is yoktur. */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  /** Aciklamali ve aralikli double parametre tanimlar. */
  void declareDouble(
    const std::string & name, double default_value, const std::string & description,
    double low, double high)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = low;
    range.to_value = high;
    descriptor.floating_point_range.push_back(range);
    declare_parameter(name, default_value, descriptor);
  }

  /** Aciklamali metin parametresi tanimlar. */
  void declareText(
    const std::string & name, const std::string & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    declare_parameter(name, default_value, descriptor);
  }

  /** Tum parametreleri tanimlar. */
  void declareParameters()
  {
    declareText("base_frame", "base_link", "Govde cercevesi");
    declareText("odom_topic", "/odometry/filtered", "Yaw ve donme hizi kaynagi (EKF)");
    declareText("scan_topic", "/scan", "LaserScan konusu");
    declareText("cmd_vel_out_topic", "/cmd_vel_recovery", "Kurtarma komutu (monitor recovery profili)");
    declareText("action_name", "/agv_recovery/recover", "Recover action adi");
    declareDouble("control_rate", 20.0, "Kontrol dongusu sikligi [Hz]", 5.0, 100.0);
    declareDouble("body_length", 0.0, "Govde boyu [m]; robot.yaml", 0.0, 3.0);
    declareDouble("body_width", 0.0, "Govde eni [m]; robot.yaml", 0.0, 3.0);
    declareDouble("front_edge_length", 0.0, "Sekizgen on/arka duz kenar [m]; robot.yaml", 0.0, 3.0);
    declareDouble("side_edge_length", 0.0, "Sekizgen yan duz kenar [m]; robot.yaml", 0.0, 3.0);
    declareDouble("turn_margin", 0.03, "Donus yonu seciminde sekizgene eklenen pay [m]", 0.0, 0.5);
    declareDouble("clearance_margin_front", 0.35, "Engel gorulme kutusu on payi [m]", 0.0, 2.0);
    declareDouble("clearance_margin_rear", 0.05, "Engel gorulme kutusu arka payi [m]", 0.0, 2.0);
    declareDouble("clearance_margin_side", 0.05, "Engel gorulme kutusu yan payi [m]", 0.0, 2.0);
    declareDouble("range_min", 0.05, "Bundan yakin isinlar atilir [m]", 0.0, 5.0);
    declareDouble("range_max", 10.0, "Bundan uzak isinlar atilir [m]", 0.5, 60.0);
    declareDouble("max_turn_deg", 180.0, "En fazla donus [derece]; 180 tam arkasi", 10.0, 360.0);
    declareDouble(
      "clearance_turn_deg", 100.0, "Engelin en son goruldugu acidan sonra donus [derece]", 0.0,
      360.0);
    declareDouble("turn_rate_max", 0.4, "Azami donus hizi [rad/s]", 0.05, 2.0);
    declareDouble("turn_rate_min", 0.15, "Taban donus hizi [rad/s]", 0.0, 1.0);
    declareDouble("turn_alpha_decel", 0.6, "Donus karekok profili yavaslamasi [rad/s^2]", 0.05, 10.0);
    declareDouble("turn_alpha_max", 0.8, "Donus ivme siniri [rad/s^2]", 0.05, 10.0);
    declareDouble("finish_tolerance_deg", 3.0, "Hedef aciya bu kadar kalinca biter [derece]", 0.1, 30.0);
    declareDouble("stall_time", 3.0, "Komuta ragmen donulmezse yon degisir [s]", 0.5, 30.0);
    declareDouble("stopped_rate", 0.03, "Durmus sayilan donme hizi [rad/s]", 0.001, 0.5);
    declareDouble("timeout", 40.0, "Manevranin en uzun suresi [s]", 5.0, 300.0);
    declare_parameter("max_direction_changes", 1);
    declare_parameter("min_points", 3);
  }

  /** Govde cokgenlerini ve donus manevrasi ayarlarini parametrelerden kurar. */
  void readManeuverParams(double length_m, double width_m)
  {
    const double turn_margin_m = get_parameter("turn_margin").as_double();
    turn_footprint_ = agv_nav_core::inflatePolygon(
      agv_nav_core::makeOctagonPolygon(
        length_m, width_m, get_parameter("front_edge_length").as_double(),
        get_parameter("side_edge_length").as_double()),
      turn_margin_m, turn_margin_m, turn_margin_m);
    clearance_box_ = agv_nav_core::inflatePolygon(
      agv_nav_core::makeBoxPolygon({-length_m / 2.0, length_m / 2.0, -width_m / 2.0, width_m / 2.0}),
      get_parameter("clearance_margin_front").as_double(),
      get_parameter("clearance_margin_rear").as_double(),
      get_parameter("clearance_margin_side").as_double());
    body_box_ = agv_nav_core::makeBoxPolygon(
      {-length_m / 2.0, length_m / 2.0, -width_m / 2.0, width_m / 2.0});
    min_points_ = static_cast<std::size_t>(get_parameter("min_points").as_int());
    range_min_m_ = get_parameter("range_min").as_double();
    range_max_m_ = get_parameter("range_max").as_double();
    TurnAroundParams params;
    params.max_turn_rad = get_parameter("max_turn_deg").as_double() * kDegreesToRad;
    params.clearance_turn_rad = get_parameter("clearance_turn_deg").as_double() * kDegreesToRad;
    params.finish_tolerance_rad = get_parameter("finish_tolerance_deg").as_double() * kDegreesToRad;
    params.pivot = {
      get_parameter("turn_rate_max").as_double(), get_parameter("turn_rate_min").as_double(),
      get_parameter("turn_alpha_decel").as_double(), params.finish_tolerance_rad};
    params.angular_accel_rad_s2 = get_parameter("turn_alpha_max").as_double();
    params.stall_time_s = get_parameter("stall_time").as_double();
    params.stopped_rate_rad_s = get_parameter("stopped_rate").as_double();
    params.max_direction_changes =
      static_cast<int>(get_parameter("max_direction_changes").as_int());
    params.timeout_s = get_parameter("timeout").as_double();
    turn_params_ = params;
    // Yon seciminde tum donus (max_turn) boyunca carpisma aranir.
    arc_.horizon_s = params.max_turn_rad / params.pivot.max_rate_rad_s + 1.0;
  }

  /** Dugum aktif ve bos ise hedefi kabul eder. */
  rclcpp_action::GoalResponse onGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Recover::Goal>)
  {
    if (!is_active_ || active_goal_ || pending_goal_) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /** Bekleyen hedefi baslatir: yon secer ve donus manevrasini kurar. */
  void startPendingGoal()
  {
    active_goal_ = pending_goal_;
    pending_goal_.reset();
    const auto goal = active_goal_->get_goal();
    if (goal->reason != Recover::Goal::REASON_BOXED_IN) {
      finishGoal(false, "takilma merdiveni (REASON_STUCK) henuz yazilmadi", false);
      return;
    }
    if (!last_odom_) {
      finishGoal(false, "odometri yok", false);
      return;
    }
    const std::vector<agv_nav_core::Point2D> points = readPoints();
    const double direction = chooseTurnDirection(
      points, turn_footprint_, arc_, min_points_, turn_params_.pivot.max_rate_rad_s);
    turn_around_ = std::make_unique<TurnAround>(turn_params_);
    turn_around_->start(direction, readYaw());
    RCLCPP_INFO(
      get_logger(), "donus kurtarmasi basladi: %s, %zu tarama noktasi",
      direction > 0.0 ? "sola" : "saga", points.size());
  }

  /** Kontrol dongusu: bekleyen hedefi baslatir, suren manevrayi bir adim ilerletir. */
  void onTimer()
  {
    if (pending_goal_ && !active_goal_) {
      startPendingGoal();
    }
    if (!active_goal_ || !turn_around_) {
      return;
    }
    if (active_goal_->is_canceling()) {
      finishGoal(false, "iptal edildi", false, true);
      return;
    }
    const bool is_obstacle_seen = countPointsInside(readPoints(), clearance_box_) >= min_points_;
    const TurnAroundStep step = turn_around_->update(
      readYaw(), last_odom_->twist.twist.angular.z, is_obstacle_seen, period_s_);
    if (step.changed_direction) {
      RCLCPP_WARN(get_logger(), "donus kesildi, yon degisiyor");
    }
    publishCommand(step.command);
    auto feedback = std::make_shared<Recover::Feedback>();
    feedback->primitive = Recover::Result::PRIMITIVE_R8_TURN_AROUND;
    feedback->turned_rad = static_cast<float>(step.turned_rad);
    active_goal_->publish_feedback(feedback);
    if (step.is_finished) {
      finishGoal(true, "donus tamamlandi", false);
    } else if (step.has_failed) {
      finishGoal(false, "iki yonde de donulemedi ya da sure doldu", false);
    }
  }

  /** Suren hedefi sonuclandirir ve sifir komut yayinlar. */
  void finishGoal(bool freed, const std::string & message, bool abort_only, bool canceled = false)
  {
    if (cmd_pub_ && cmd_pub_->is_activated()) {
      publishCommand({});
    }
    if (!active_goal_) {
      return;
    }
    auto result = std::make_shared<Recover::Result>();
    result->freed = freed;
    result->last_primitive = Recover::Result::PRIMITIVE_R8_TURN_AROUND;
    result->message = message;
    if (canceled) {
      active_goal_->canceled(result);
    } else if (freed && !abort_only) {
      active_goal_->succeed(result);
    } else {
      active_goal_->abort(result);
    }
    RCLCPP_INFO(get_logger(), "kurtarma bitti: %s", message.c_str());
    active_goal_.reset();
    turn_around_.reset();
  }

  /** Twist komutu yayinlar. */
  void publishCommand(const agv_nav_core::Twist2D & command)
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_mps;
    message.angular.z = command.angular_rad_s;
    cmd_pub_->publish(message);
  }

  /** Son odometriden yaw'i dondurur [rad]. */
  double readYaw() const
  {
    const auto & q = last_odom_->pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  /** Son taramayi base_link noktalarina cevirir; govdenin icine dusenleri atar. */
  std::vector<agv_nav_core::Point2D> readPoints()
  {
    std::vector<agv_nav_core::Point2D> kept;
    if (!last_scan_ || (!has_transform_ && !updateTransform(last_scan_->header.frame_id))) {
      return kept;
    }
    const agv_nav_core::ScanGeometry geometry{
      last_scan_->angle_min, last_scan_->angle_increment,
      std::max<double>(last_scan_->range_min, range_min_m_),
      std::min<double>(last_scan_->range_max, range_max_m_)};
    for (const auto & point :
      agv_nav_core::convertScanToPoints(last_scan_->ranges, geometry, transform_))
    {
      if (!agv_nav_core::isPointInPolygon(point, body_box_)) {
        kept.push_back(point);
      }
    }
    return kept;
  }

  /** Lidar cercevesinden base_link'e sabit donusumu TF'ten alir. */
  bool updateTransform(const std::string & scan_frame)
  {
    try {
      const auto stamped =
        tf_buffer_->lookupTransform(base_frame_, scan_frame, tf2::TimePointZero);
      const auto & r = stamped.transform.rotation;
      const tf2::Matrix3x3 matrix(tf2::Quaternion(r.x, r.y, r.z, r.w));
      transform_ = {
        matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1],
        stamped.transform.translation.x, stamped.transform.translation.y};
      has_transform_ = true;
    } catch (const tf2::TransformException &) {
      has_transform_ = false;
    }
    return has_transform_;
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;               /**< TF tamponu. */
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  /**< TF dinleyicisi. */
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;  /**< Tarama. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;      /**< Odometri. */
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp_action::Server<Recover>::SharedPtr action_server_;  /**< Recover sunucusu. */
  rclcpp::TimerBase::SharedPtr timer_;                       /**< Kontrol dongusu. */
  std::shared_ptr<GoalHandle> pending_goal_;                 /**< Kabul edilmis, baslamamis hedef. */
  std::shared_ptr<GoalHandle> active_goal_;                  /**< Suren hedef. */
  std::unique_ptr<TurnAround> turn_around_;                  /**< Suren donus manevrasi. */
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;    /**< Son tarama. */
  nav_msgs::msg::Odometry::ConstSharedPtr last_odom_;        /**< Son odometri. */
  agv_nav_core::PlanarTransform transform_;                  /**< Lidar -> base_link. */
  agv_nav_core::Polygon turn_footprint_;   /**< Yon seciminde kullanilan payli sekizgen. */
  agv_nav_core::Polygon clearance_box_;    /**< Engelin "goruldugu" bolge (nav payli govde). */
  agv_nav_core::Polygon body_box_;         /**< Kendi parcalarini ayiklamak icin govde. */
  agv_nav_core::ArcParams arc_;            /**< Yon secimi carpisma suresi ayarlari. */
  TurnAroundParams turn_params_;           /**< Donus manevrasi ayarlari. */
  std::string base_frame_;                 /**< Govde cercevesi. */
  std::size_t min_points_{3};              /**< Engel icin gereken en az nokta. */
  double range_min_m_{0.05};               /**< En kisa menzil [m]. */
  double range_max_m_{10.0};               /**< En uzun menzil [m]. */
  double period_s_{0.05};                  /**< Kontrol periyodu [s]. */
  bool has_transform_{false};              /**< transform_ gecerli mi. */
  bool is_active_{false};                  /**< Lifecycle aktif mi. */
};

}  // namespace agv_recovery

/** Kurtarma dugumunu baslatir ve kapanana kadar calistirir. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<agv_recovery::RecoveryNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
