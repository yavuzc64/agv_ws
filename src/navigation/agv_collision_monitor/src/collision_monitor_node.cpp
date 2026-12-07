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

#include "agv_collision_monitor/collision_monitor_node.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include "agv_collision_monitor/scan_source.hpp"
#include "agv_nav_core/geometry.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace agv_collision_monitor
{

namespace
{

using agv_nav_msgs::msg::MonitorState;
using nav2_util::CallbackReturn;

/** Aciklamali ve aralikli bir double parametre tanimlar. */
void declareDouble(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & name, double default_value,
  const std::string & description, double low, double high)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = low;
  range.to_value = high;
  descriptor.floating_point_range.push_back(range);
  node.declare_parameter(name, default_value, descriptor);
}

/** Aciklamali bir metin ya da mantiksal parametre tanimlar. */
template<typename ValueT>
void declarePlain(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & name,
  const ValueT & default_value, const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  node.declare_parameter(name, default_value, descriptor);
}

/** Twist mesajini cekirdek hiz tipine cevirir. */
agv_nav_core::Twist2D toTwist2D(const geometry_msgs::msg::Twist & message)
{
  return {message.linear.x, message.angular.z};
}

}  // namespace

/** Dugumu kurar ve parametreleri tanimlar; arayuzler configure'da olusturulur. */
CollisionMonitorNode::CollisionMonitorNode(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("agv_collision_monitor", "", options)
{
  declareParameters();
}

/** Tum parametreleri aciklama ve araliklariyla tanimlar. */
void CollisionMonitorNode::declareParameters()
{
  declarePlain<std::string>(*this, "base_frame", "base_link", "Govde cercevesi");
  declarePlain<std::string>(*this, "odom_topic", "/odometry/filtered", "Olculen hiz konusu");
  declarePlain<std::string>(*this, "scan_topic", "/scan", "LaserScan konusu");
  declarePlain<std::string>(*this, "cmd_vel_in_topic", "/cmd_vel_nav", "nav profili komutu");
  declarePlain<std::string>(
    *this, "recovery_cmd_vel_in_topic", "/cmd_vel_recovery", "recovery profili komutu");
  declarePlain<std::string>(*this, "cmd_vel_out_topic", "/cmd_vel_auto", "Olceklenmis cikis");
  declarePlain<std::string>(
    *this, "state_topic", "/agv_collision_monitor/state", "MonitorState konusu");
  declarePlain<std::string>(
    *this, "debug_polygon_topic", "/agv_collision_monitor/debug_polygon", "Payli govde");
  declareDouble(*this, "control_rate", 30.0, "Kontrol dongusu sikligi [Hz]", 5.0, 100.0);
  declareDouble(*this, "body_length", 0.0, "Gercek govde boyu, x [m]; robot.yaml", 0.0, 3.0);
  declareDouble(*this, "body_width", 0.0, "Gercek govde eni, y [m]; robot.yaml", 0.0, 3.0);
  declareDouble(
    *this, "front_edge_length", 0.0, "Sekizgen govdenin on/arka duz kenari [m]; robot.yaml", 0.0,
      3.0);
  declareDouble(
    *this, "side_edge_length", 0.0, "Sekizgen govdenin yan duz kenari [m]; robot.yaml", 0.0, 3.0);
  declareDouble(*this, "margin_front", 0.10, "nav profili on pay [m]", 0.0, 2.0);
  declareDouble(*this, "margin_rear", 0.05, "Arka pay [m]", 0.0, 2.0);
  declareDouble(*this, "margin_side", 0.05, "Yan pay [m]", 0.0, 2.0);
  declareDouble(*this, "decel", 1.0, "Varsayilan fren ivmesi [m/s^2]", 0.05, 10.0);
  declareDouble(*this, "alpha_decel", 2.0, "Varsayilan acisal fren [rad/s^2]", 0.05, 20.0);
  declareDouble(*this, "actuation_delay", 0.15, "Islem + surucu gecikmesi [s]", 0.0, 2.0);
  declareDouble(
    *this, "assumed_obstacle_speed", 0.0, "Engelin yaklasma hizi varsayimi [m/s]", 0.0, 3.0);
  declareDouble(*this, "sigma_horizon", 5.0, "Carpisma suresi ufku [s]", 0.5, 30.0);
  declareDouble(*this, "range_min", 0.05, "Bundan yakin isinlar atilir [m]", 0.0, 5.0);
  declareDouble(*this, "range_max", 10.0, "Bundan uzak isinlar atilir [m]", 0.5, 60.0);
  declareDouble(*this, "k_stop", 0.05, "Olcek bunun altinda durulur", 0.0, 1.0);
  declareDouble(*this, "k_resume", 0.25, "Yeniden kalkis olcegi", 0.0, 1.0);
  declareDouble(*this, "clear_time", 1.0, "Kalkis icin temiz sure [s]", 0.0, 30.0);
  declareDouble(*this, "k_rise_rate", 1.0, "Olcegin en hizli artisi [1/s]", 0.01, 100.0);
  declareDouble(*this, "scan_timeout", 0.3, "Tarama zaman asimi [s]", 0.05, 5.0);
  declareDouble(*this, "cmd_timeout", 0.5, "Komut zaman asimi [s]", 0.05, 5.0);
  declareDouble(
    *this, "recovery_max_linear", 0.0, "recovery profili hiz tavani [m/s]; 0 = yok", 0.0, 3.0);
  declareDouble(
    *this, "fast_margin_front", 0.0, "Genis alanda ya da hizliyken on pay [m]; 0 = kapali", 0.0,
    2.0);
  declareDouble(*this, "fast_speed", 0.7, "Hizli sayilan olculen hiz [m/s]", 0.0, 2.0);
  declareDouble(*this, "fast_ramp_start", 0.3, "On payin buyumeye basladigi hiz [m/s]", 0.0, 2.0);
  declareDouble(*this, "recovery_margin_front", 0.05, "recovery profili on pay [m]", 0.0, 2.0);
  declareDouble(
    *this, "recovery_drive_margin_front", 0.35, "recovery profilinde ilerlerken on pay [m]",
    0.0, 2.0);
  declareDouble(*this, "recovery_margin_rear", 0.03, "recovery profili arka pay [m]", 0.0, 2.0);
  declareDouble(*this, "recovery_margin_side", 0.03, "recovery profili yan pay [m]", 0.0, 2.0);
  declarePlain<bool>(
    *this, "pivot_uses_recovery_body", true,
    "Yerinde donus her profilde sekizgen govde ve recovery paylariyla denetlensin");
  declareDouble(
    *this, "pivot_linear_threshold", 0.05,
      "Bunun altindaki dogrusal hiz yerinde donus sayilir [m/s]",
    0.0, 0.5);
  declarePlain<bool>(
    *this, "field_gate_enabled", true,
    "Yerinde donus Hokuyo pivot modu onaylanana kadar, ilerleme pivot modu bitene kadar bekler");
  declarePlain<std::string>(
    *this, "field_mode_topic", "/agv_manager/field_mode",
    "agv_manager alan modu konusu (agv_nav_msgs/FieldMode)");
  declareDouble(
    *this, "escape_margin", 0.03, "Pay bandindan kacarken gecerli sert pay [m]", 0.0, 0.5);
  declareDouble(
    *this, "escape_approach_tolerance", 0.01,
    "Pay bandindaki noktaya bundan hizli yaklasan komut durdurulur [m/s]", 0.0, 0.5);
  rcl_interfaces::msg::ParameterDescriptor points_descriptor;
  points_descriptor.description = "Kritik sure icin gereken en az lidar noktasi";
  rcl_interfaces::msg::IntegerRange points_range;
  points_range.from_value = 1;
  points_range.to_value = 100;
  points_descriptor.integer_range.push_back(points_range);
  declare_parameter("min_points", 3, points_descriptor);
}

/** Parametrelerden monitor mantiginin ayarlarini kurar. */
MonitorParams CollisionMonitorNode::readMonitorParams()
{
  MonitorParams params;
  const double length_m = get_parameter("body_length").as_double();
  const double width_m = get_parameter("body_width").as_double();
  params.decel_mps2 = get_parameter("decel").as_double();
  params.angular_decel_rad_s2 = get_parameter("alpha_decel").as_double();
  params.actuation_delay_s = get_parameter("actuation_delay").as_double();
  params.assumed_obstacle_speed_mps = get_parameter("assumed_obstacle_speed").as_double();
  params.min_points = static_cast<std::size_t>(get_parameter("min_points").as_int());
  params.escape_margin_m = get_parameter("escape_margin").as_double();
  params.pivot_uses_recovery_body = get_parameter("pivot_uses_recovery_body").as_bool();
  params.pivot_linear_threshold_mps = get_parameter("pivot_linear_threshold").as_double();
  params.field_gate_enabled = get_parameter("field_gate_enabled").as_bool();
  params.escape_approach_tolerance_mps = get_parameter("escape_approach_tolerance").as_double();
  params.arc.horizon_s = get_parameter("sigma_horizon").as_double();
  params.governor = {
    get_parameter("k_stop").as_double(), get_parameter("k_resume").as_double(),
    get_parameter("clear_time").as_double(), get_parameter("k_rise_rate").as_double()};
  // nav: gercek govdeyi kapsayan dikdortgen, payli. recovery: sasinin sekizgeni, PLC seviyesine
  // yakin kucuk paylarla; pahli koseler yerinde donuste dikdortgenden daha kucuk alan supurur.
  params.nav = {
    false, 0.0, agv_nav_core::makeBoxPolygon(
      {-length_m / 2.0, length_m / 2.0, -width_m / 2.0, width_m / 2.0}),
    get_parameter("margin_front").as_double(), get_parameter("margin_rear").as_double(),
    get_parameter("margin_side").as_double()};
  params.recovery = {
    true, get_parameter("recovery_max_linear").as_double(),
    agv_nav_core::makeOctagonPolygon(
      length_m, width_m, get_parameter("front_edge_length").as_double(),
      get_parameter("side_edge_length").as_double()),
    get_parameter("recovery_margin_front").as_double(),
    get_parameter("recovery_margin_rear").as_double(),
    get_parameter("recovery_margin_side").as_double()};
  params.recovery_drive_margin_front_m =
    get_parameter("recovery_drive_margin_front").as_double();
  params.fast_margin_front_m = get_parameter("fast_margin_front").as_double();
  params.fast_speed_mps = get_parameter("fast_speed").as_double();
  params.fast_ramp_start_mps = get_parameter("fast_ramp_start").as_double();
  return params;
}

/** Parametreleri okur, mantigi ve ROS arayuzlerini kurar; govde olcusu yoksa basarisiz olur. */
CallbackReturn CollisionMonitorNode::on_configure(const rclcpp_lifecycle::State &)
{
  const MonitorParams params = readMonitorParams();
  if (get_parameter("body_length").as_double() <= 0.0 ||
    get_parameter("body_width").as_double() <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "body_length ve body_width verilmeli (robot.yaml, launch)");
    return CallbackReturn::FAILURE;
  }
  if (params.governor.resume_scale <= params.governor.stop_scale) {
    RCLCPP_ERROR(get_logger(), "k_resume, k_stop'tan buyuk olmali");
    return CallbackReturn::FAILURE;
  }
  logic_ = std::make_unique<MonitorLogic>(params);
  base_frame_ = get_parameter("base_frame").as_string();
  control_period_s_ = 1.0 / get_parameter("control_rate").as_double();
  cmd_timeout_s_ = get_parameter("cmd_timeout").as_double();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  point_source_ = std::make_unique<ScanSource>(
    *this, tf_buffer_,
    ScanSourceParams{
      get_parameter("scan_topic").as_string(), base_frame_,
      get_parameter("range_min").as_double(), get_parameter("range_max").as_double(),
      get_parameter("scan_timeout").as_double()});
  createInterfaces();
  return CallbackReturn::SUCCESS;
}

/** Abonelikleri, yayinlari, profil servisini ve kontrol zamanlayicisini olusturur. */
void CollisionMonitorNode::createInterfaces()
{
  const rclcpp::QoS command_qos = rclcpp::QoS(1).reliable();
  nav_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    get_parameter("cmd_vel_in_topic").as_string(), command_qos,
    [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
      nav_command_ = {toTwist2D(*message), now(), true};
    });
  recovery_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    get_parameter("recovery_cmd_vel_in_topic").as_string(), command_qos,
    [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
      recovery_command_ = {toTwist2D(*message), now(), true};
    });
  field_mode_sub_ = create_subscription<agv_nav_msgs::msg::FieldMode>(
    get_parameter("field_mode_topic").as_string(),
    rclcpp::QoS(1).reliable().transient_local(),
    [this](agv_nav_msgs::msg::FieldMode::ConstSharedPtr message) {
      field_mode_ = static_cast<FieldMode>(message->confirmed);
      field_linear_cap_mps_ = message->linear_cap;
      is_wide_field_ = message->confirmed == agv_nav_msgs::msg::FieldMode::MODE_WIDE ||
      message->requested == agv_nav_msgs::msg::FieldMode::MODE_WIDE;
      has_field_mode_ = true;
    });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    get_parameter("odom_topic").as_string(), rclcpp::QoS(5),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
      measured_twist_ = toTwist2D(message->twist.twist);
    });
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
    get_parameter("cmd_vel_out_topic").as_string(), command_qos);
  state_pub_ = create_publisher<MonitorState>(get_parameter("state_topic").as_string(), 10);
  polygon_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
    get_parameter("debug_polygon_topic").as_string(), 1);
  profile_service_ = create_service<agv_nav_msgs::srv::SetMonitorProfile>(
    "~/set_profile",
    std::bind(
      &CollisionMonitorNode::onSetProfile, this, std::placeholders::_1, std::placeholders::_2));
}

/** Yayinlari acar, kontrol dongusunu baslatir ve lifecycle yoneticisine baglanir. */
CallbackReturn CollisionMonitorNode::on_activate(const rclcpp_lifecycle::State &)
{
  cmd_pub_->on_activate();
  state_pub_->on_activate();
  polygon_pub_->on_activate();
  logic_->reset();
  timer_ = create_wall_timer(
    std::chrono::duration<double>(control_period_s_),
    std::bind(&CollisionMonitorNode::onTimer, this));
  createBond();
  return CallbackReturn::SUCCESS;
}

/** Kontrol dongusunu durdurur; son olarak sifir komut yayinlar. */
CallbackReturn CollisionMonitorNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  cmd_pub_->publish(geometry_msgs::msg::Twist());
  cmd_pub_->on_deactivate();
  state_pub_->on_deactivate();
  polygon_pub_->on_deactivate();
  destroyBond();
  return CallbackReturn::SUCCESS;
}

/** Tum arayuzleri ve mantigi birakir. */
CallbackReturn CollisionMonitorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  nav_cmd_sub_.reset();
  recovery_cmd_sub_.reset();
  odom_sub_.reset();
  field_mode_sub_.reset();
  cmd_pub_.reset();
  state_pub_.reset();
  polygon_pub_.reset();
  profile_service_.reset();
  point_source_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  logic_.reset();
  return CallbackReturn::SUCCESS;
}

/** Kapanista yapilacak ek is yoktur. */
CallbackReturn CollisionMonitorNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

/**
 * Kontrol dongusu: noktalari okur, gecerli profilin komutunu olcekler ve yayinlar. Tarama ya
 * da TF arizasinda ve STOPPED durumunda sifir komut yayinlamaya devam eder; boylece twist_mux
 * girdisi canli kalir ve eski bir komut surucuye ulasmaz.
 */
void CollisionMonitorNode::onTimer()
{
  const rclcpp::Time current = now();
  PointReading reading = point_source_->read(current);
  MonitorInput input;
  input.command = selectCommand(current);
  input.measured = measured_twist_;
  input.points = std::move(reading.points);
  input.scan_age_s = reading.age_s;
  input.dt_s = control_period_s_;
  input.has_fault = !reading.fault_reason.empty();
  input.profile = profile_;
  input.has_field_mode = has_field_mode_;
  input.field_mode = field_mode_;
  input.field_linear_cap_mps = field_linear_cap_mps_;
  input.is_wide_field = is_wide_field_;
  publishOutputs(logic_->step(input), reading.fault_reason, current);
  publishFootprint(current);
}

/** Gecerli profilin son komutunu dondurur; komut yok ya da zaman asimina ugradiysa sifir. */
agv_nav_core::Twist2D CollisionMonitorNode::selectCommand(const rclcpp::Time & now) const
{
  const StampedTwist & command = profile_ == Profile::RECOVERY ? recovery_command_ : nav_command_;
  if (!command.is_received || (now - command.stamp).seconds() > cmd_timeout_s_) {
    return {};
  }
  return command.twist;
}

/** Olceklenmis komutu ve monitor durumunu yayinlar. */
void CollisionMonitorNode::publishOutputs(
  const MonitorOutput & output, const std::string & fault_reason, const rclcpp::Time & now)
{
  geometry_msgs::msg::Twist command;
  command.linear.x = output.command.linear_mps;
  command.angular.z = output.command.angular_rad_s;
  cmd_pub_->publish(command);

  MonitorState state;
  state.header.stamp = now;
  state.header.frame_id = base_frame_;
  state.state = static_cast<uint8_t>(output.status);
  state.profile = static_cast<uint8_t>(profile_);
  state.scale = static_cast<float>(output.scale);
  state.time_to_collision = static_cast<float>(output.time_to_collision_s);
  state.free_distance = static_cast<float>(output.free_distance_m);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  state.critical_point.x = output.has_critical_point ? output.critical_point.x_m : nan;
  state.critical_point.y = output.has_critical_point ? output.critical_point.y_m : nan;
  state.critical_point.z = output.has_critical_point ? 0.0 : nan;
  state.fault_reason = fault_reason;
  state.pivot_requested = output.pivot_requested;
  state_pub_->publish(state);
}

/** Son adimda kullanilan payli govde cokgenini RViz icin yayinlar. */
void CollisionMonitorNode::publishFootprint(const rclcpp::Time & now)
{
  geometry_msgs::msg::PolygonStamped polygon;
  polygon.header.stamp = now;
  polygon.header.frame_id = base_frame_;
  for (const agv_nav_core::Point2D & corner : logic_->inflatedFootprint()) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(corner.x_m);
    point.y = static_cast<float>(corner.y_m);
    polygon.polygon.points.push_back(point);
  }
  polygon_pub_->publish(polygon);
}

/** Profil degistirme istegini uygular; bilinmeyen profil reddedilir. */
void CollisionMonitorNode::onSetProfile(
  const std::shared_ptr<agv_nav_msgs::srv::SetMonitorProfile::Request> request,
  std::shared_ptr<agv_nav_msgs::srv::SetMonitorProfile::Response> response)
{
  using Request = agv_nav_msgs::srv::SetMonitorProfile::Request;
  if (request->profile != Request::PROFILE_NAV && request->profile != Request::PROFILE_RECOVERY) {
    response->success = false;
    response->message = "bilinmeyen profil";
    return;
  }
  profile_ = request->profile == Request::PROFILE_RECOVERY ? Profile::RECOVERY : Profile::NAV;
  response->success = true;
  response->message = profile_ == Profile::RECOVERY ? "recovery" : "nav";
  RCLCPP_INFO(get_logger(), "profil: %s", response->message.c_str());
}

}  // namespace agv_collision_monitor
