#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "roboteq_driver/diff_drive.hpp"
#include "roboteq_driver/roboteq_client.hpp"

namespace rd = roboteq_driver;
using std::placeholders::_1;
using std::placeholders::_2;
using steady = std::chrono::steady_clock;

class RoboteqNode : public rclcpp::Node
{
public:
  RoboteqNode()
  : Node("roboteq_driver")
  {
    // ---- parameters
    const auto port = declare_parameter<std::string>("serial_port", "/dev/agv_motor_driver");
    const auto baud = declare_parameter<int>("baud", 115200);
    const auto command_mode = declare_parameter<std::string>("command_mode", "go");

    left_ch_ = declare_parameter<int>("left_channel", 2);
    right_ch_ = declare_parameter<int>("right_channel", 1);
    left_motor_sign_ = declare_parameter<int>("left_motor_sign", 1);
    right_motor_sign_ = declare_parameter<int>("right_motor_sign", 1);
    left_enc_sign_ = declare_parameter<int>("left_encoder_sign", 1);
    right_enc_sign_ = declare_parameter<int>("right_encoder_sign", 1);

    geom_.wheel_radius = declare_parameter<double>("wheel_radius", 0.10);
    geom_.track_width = declare_parameter<double>("track_width", 0.50);
    geom_.gear_ratio = declare_parameter<double>("gear_ratio", 1.0);
    geom_.encoder_ppr = declare_parameter<int>("encoder_ppr", 1024);

    max_motor_rpm_ = declare_parameter<double>("max_motor_rpm", 600.0);
    max_linear_ = declare_parameter<double>("max_linear_vel", 0.5);
    max_angular_ = declare_parameter<double>("max_angular_vel", 1.0);
    lin_accel_ = declare_parameter<double>("linear_accel", 0.5);
    lin_decel_ = declare_parameter<double>("linear_decel", 1.0);
    ang_accel_ = declare_parameter<double>("angular_accel", 1.0);
    ang_decel_ = declare_parameter<double>("angular_decel", 2.0);
    cmd_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.25);
    ramp_override_max_ = declare_parameter<double>("ramp_override_max", 2.0);
    ramp_override_timeout_ = declare_parameter<double>("ramp_override_timeout", 0.3);
    const double command_rate = declare_parameter<double>("command_rate", 50.0);

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    left_joint_ = declare_parameter<std::string>("left_wheel_joint", "left_wheel_joint");
    right_joint_ = declare_parameter<std::string>("right_wheel_joint", "right_wheel_joint");
    pose_cov_ = declare_parameter<std::vector<double>>(
      "pose_covariance_diagonal", {1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2});
    twist_cov_ = declare_parameter<std::vector<double>>(
      "twist_covariance_diagonal", {1e-3, 1e6, 1e6, 1e6, 1e6, 1e-2});
    const double glitch = declare_parameter<double>("odom_glitch_speed", 10.0);
    const double twist_window = declare_parameter<double>("twist_window", 0.05);

    rd::ClientConfig cc;
    cc.port = port;
    cc.baud = baud;
    cc.max_motor_rpm = max_motor_rpm_;
    cc.stream_interval_ms = declare_parameter<int>("stream_interval_ms", 5);
    cc.force_poll = declare_parameter<bool>("force_poll", false);
    cc.poll_hz = declare_parameter<int>("poll_hz", 50);
    cc.expected_encoder_ppr = geom_.encoder_ppr;
    cc.require_closed_loop_speed = declare_parameter<bool>("require_closed_loop_speed", true);
    cc.stamp_latency_s = declare_parameter<double>("stamp_latency", 0.0);
    cc.telemetry_timeout_s = declare_parameter<double>("telemetry_timeout", 0.5);
    cc.reconnect_period_s = declare_parameter<double>("reconnect_period", 1.0);
    if (command_mode == "go") {
      cc.command_mode = rd::CommandMode::Go;
    } else if (command_mode == "speed") {
      cc.command_mode = rd::CommandMode::Speed;
    } else {
      throw std::invalid_argument("command_mode must be 'go' or 'speed'");
    }

    validate();
    max_wheel_rad_s_ = max_motor_rpm_ / 60.0 * rd::kTwoPi / geom_.gear_ratio;
    odom_.configure(geom_, glitch, twist_window);

    // ---- interfaces
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("wheel_odom", 20);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 5);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 5);
    if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);}

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, std::bind(&RoboteqNode::onCmdVel, this, _1));
    ramp_sub_ = create_subscription<std_msgs::msg::Float64>(
      "ramp_override", 1, [this](const std_msgs::msg::Float64::SharedPtr msg) {
        ramp_request_ = msg->data;
        ramp_request_time_ = steady::now();
        have_ramp_request_ = true;
      });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/reset_odometry", std::bind(&RoboteqNode::onResetOdom, this, _1, _2));
    estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/emergency_stop", std::bind(&RoboteqNode::onEStop, this, _1, _2));
    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_faults", std::bind(&RoboteqNode::onClearFaults, this, _1, _2));

    // ---- controller link
    cc.clock = [this]() {return get_clock()->now().nanoseconds();};
    cc.log = [this](rd::LogLevel l, const std::string & m) {
        switch (l) {
          case rd::LogLevel::Info: RCLCPP_INFO(get_logger(), "%s", m.c_str()); break;
          case rd::LogLevel::Warn: RCLCPP_WARN(get_logger(), "%s", m.c_str()); break;
          case rd::LogLevel::Error: RCLCPP_ERROR(get_logger(), "%s", m.c_str()); break;
        }
      };
    client_ = std::make_unique<rd::RoboteqClient>(cc);
    client_->setCountsCallback(std::bind(&RoboteqNode::onCounts, this, _1));

    last_tick_ = steady::now();
    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / command_rate), std::bind(&RoboteqNode::onControl, this));
    diag_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), std::bind(&RoboteqNode::onDiagnostics, this));

    client_->start();
    RCLCPP_INFO(
      get_logger(), "roboteq_driver on %s: wheel r=%.4f m, track=%.3f m, gear=%.3f, "
      "%.0f counts/wheel rev, max motor %.0f rpm (%.2f m/s)",
      port.c_str(), geom_.wheel_radius, geom_.track_width, geom_.gear_ratio,
      geom_.countsPerWheelRev(), max_motor_rpm_, max_wheel_rad_s_ * geom_.wheel_radius);
  }

  ~RoboteqNode() override
  {
    if (client_) {
      client_->stopMotors();
      client_.reset();   // joins the worker thread before the callbacks' state goes away
    }
  }

private:
  void validate() const
  {
    auto bad = [](const std::string & m) {throw std::invalid_argument(m);};
    if (geom_.wheel_radius <= 0 || geom_.track_width <= 0 || geom_.gear_ratio <= 0) {
      bad("wheel_radius, track_width and gear_ratio must be positive");
    }
    if (geom_.encoder_ppr <= 0) {bad("encoder_ppr must be positive");}
    if (!((left_ch_ == 1 && right_ch_ == 2) || (left_ch_ == 2 && right_ch_ == 1))) {
      bad("left_channel/right_channel must be a permutation of {1, 2}");
    }
    for (int s : {left_motor_sign_, right_motor_sign_, left_enc_sign_, right_enc_sign_}) {
      if (s != 1 && s != -1) {bad("motor/encoder signs must be +1 or -1");}
    }
    if (max_motor_rpm_ <= 0 || max_linear_ <= 0 || max_angular_ <= 0) {
      bad("max_motor_rpm, max_linear_vel and max_angular_vel must be positive");
    }
    if (lin_accel_ <= 0 || lin_decel_ <= 0 || ang_accel_ <= 0 || ang_decel_ <= 0) {
      bad("accel/decel limits must be positive");
    }
    if (ramp_override_max_ < 0.0 || ramp_override_timeout_ <= 0.0) {
      bad("ramp_override_max must be >= 0 and ramp_override_timeout positive");
    }
    if (get_parameter("twist_window").as_double() < 0.0) {bad("twist_window must be >= 0");}
    if (pose_cov_.size() != 6 || twist_cov_.size() != 6) {
      bad("covariance diagonals need 6 entries");
    }
  }

  // ---------------------------------------------------------------- worker-thread callback
  void onCounts(const rd::CountSample & s)
  {
    auto sign = [](std::int32_t c, int sg) {
        return sg < 0 ? static_cast<std::int32_t>(0u - static_cast<std::uint32_t>(c)) : c;
      };
    const std::int32_t l = sign(s.counts[left_ch_ - 1], left_enc_sign_);
    const std::int32_t r = sign(s.counts[right_ch_ - 1], right_enc_sign_);
    std::lock_guard<std::mutex> lk(odom_mutex_);
    if (s.link_epoch != odom_epoch_) {
      odom_epoch_ = s.link_epoch;
      odom_.rebaseline();
    }
    odom_.update(s.stamp_ns, l, r);
  }

  // ---------------------------------------------------------------- executor thread
  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring non-finite cmd_vel");
      return;
    }
    cmd_v_ = msg->linear.x;
    cmd_w_ = msg->angular.z;
    last_cmd_ = steady::now();
    have_cmd_ = true;
  }

  void onControl()
  {
    const auto t = steady::now();
    const double dt = std::min(0.2, std::max(1e-3, std::chrono::duration<double>(t - last_tick_).count()));
    last_tick_ = t;

    const rd::Status st = client_->status();
    const bool link_ok = st.link == rd::LinkState::Running;
    const bool faulted = st.have_flags && st.fault_flags != 0;
    const bool fresh = have_cmd_ &&
      std::chrono::duration<double>(t - last_cmd_).count() <= cmd_timeout_;

    if (!link_ok || faulted) {
      cur_v_ = cur_w_ = 0.0;
    } else if (!fresh) {
      // Same behaviour as the tested drive script: a lost command source stops at once.
      cur_v_ = cur_w_ = 0.0;
      if (have_cmd_ && !timeout_logged_) {
        RCLCPP_WARN(get_logger(), "cmd_vel timeout, stopping");
        timeout_logged_ = true;
      }
    } else {
      timeout_logged_ = false;
      const double tv = std::max(-max_linear_, std::min(max_linear_, cmd_v_));
      const double tw = std::max(-max_angular_, std::min(max_angular_, cmd_w_));
      const double age = have_ramp_request_ ?
        std::chrono::duration<double>(t - ramp_request_time_).count() :
        std::numeric_limits<double>::infinity();
      const double accel = rd::boostedRamp(
        lin_accel_, ramp_request_, age, ramp_override_timeout_, ramp_override_max_);
      const double decel = rd::boostedRamp(
        lin_decel_, ramp_request_, age, ramp_override_timeout_, ramp_override_max_);
      cur_v_ = rd::rampToward(cur_v_, tv, dt, accel, decel);
      // The temporary ramp is a wheel acceleration; in rad/s^2 that is 2 / track times as much.
      const double per_m = 2.0 / geom_.track_width;
      cur_w_ = rd::rampToward(
        cur_w_, tw, dt,
        rd::boostedRamp(
          ang_accel_, ramp_request_ * per_m, age, ramp_override_timeout_,
          ramp_override_max_ * per_m),
        rd::boostedRamp(
          ang_decel_, ramp_request_ * per_m, age, ramp_override_timeout_,
          ramp_override_max_ * per_m));
      rd::saturateTwist(cur_v_, cur_w_, geom_, max_wheel_rad_s_);
    }
    if (faulted && !fault_logged_) {
      std::ostringstream os;
      for (const auto & n : rd::decodeFaultFlags(st.fault_flags)) {os << n << ' ';}
      RCLCPP_ERROR(get_logger(), "controller fault flags 0x%x: %s", st.fault_flags, os.str().c_str());
    }
    fault_logged_ = faulted;

    if (link_ok) {
      const rd::WheelSpeeds ws = rd::twistToWheels(cur_v_, cur_w_, geom_);
      double rpm[2];
      rpm[left_ch_ - 1] = geom_.wheelRadToMotorRpm(ws.left) * left_motor_sign_;
      rpm[right_ch_ - 1] = geom_.wheelRadToMotorRpm(ws.right) * right_motor_sign_;
      client_->setMotorRpm(rpm[0], rpm[1]);   // sent every tick: also feeds the RWD watchdog
    }

    publishOdometry();
  }

  void publishOdometry()
  {
    rd::OdomSnapshot s;
    {
      std::lock_guard<std::mutex> lk(odom_mutex_);
      s = odom_.snapshot();
    }
    if (s.seq == last_pub_seq_ || s.seq == 0) {return;}
    last_pub_seq_ = s.seq;

    const rclcpp::Time stamp(s.stamp_ns, get_clock()->get_clock_type());
    const double qz = std::sin(s.yaw / 2.0);
    const double qw = std::cos(s.yaw / 2.0);

    nav_msgs::msg::Odometry o;
    o.header.stamp = stamp;
    o.header.frame_id = odom_frame_;
    o.child_frame_id = base_frame_;
    o.pose.pose.position.x = s.x;
    o.pose.pose.position.y = s.y;
    o.pose.pose.orientation.z = qz;
    o.pose.pose.orientation.w = qw;
    o.twist.twist.linear.x = s.v;
    o.twist.twist.angular.z = s.w;
    for (int i = 0; i < 6; ++i) {
      o.pose.covariance[i * 7] = pose_cov_[i];
      o.twist.covariance[i * 7] = twist_cov_[i];
    }
    odom_pub_->publish(o);

    if (tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = o.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = s.x;
      tf.transform.translation.y = s.y;
      tf.transform.rotation.z = qz;
      tf.transform.rotation.w = qw;
      tf_->sendTransform(tf);
    }

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = {left_joint_, right_joint_};
    js.position = {s.left_pos, s.right_pos};
    js.velocity = {s.left_vel, s.right_vel};
    joint_pub_->publish(js);
  }

  void onDiagnostics()
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const rd::Status st = client_->status();
    rd::OdomSnapshot snap;
    {
      std::lock_guard<std::mutex> lk(odom_mutex_);
      snap = odom_.snapshot();
    }

    const auto t = steady::now();
    const double span = std::chrono::duration<double>(t - last_diag_).count();
    double rate = 0.0;
    if (span > 0.0 && last_diag_samples_ <= st.count_samples) {
      rate = static_cast<double>(st.count_samples - last_diag_samples_) / span;
    }
    last_diag_ = t;
    last_diag_samples_ = st.count_samples;

    DiagnosticStatus d;
    d.name = "roboteq_driver: motor controller";
    d.hardware_id = "roboteq_sbl2360t";
    d.level = DiagnosticStatus::OK;
    d.message = "OK";
    auto raise = [&d](unsigned char lvl, const std::string & m) {
        if (lvl > d.level) {
          d.level = lvl;
          d.message = m;
        }
      };

    auto join = [](const std::vector<std::string> & v) {
        std::string s;
        for (const auto & n : v) {s += (s.empty() ? "" : ",") + n;}
        return s.empty() ? std::string("none") : s;
      };
    auto add = [&d](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = k;
        kv.value = v;
        d.values.push_back(kv);
      };
    auto num = [](double v, int prec = 1) {
        std::ostringstream os;
        os.setf(std::ios::fixed);
        os.precision(prec);
        os << v;
        return os.str();
      };

    add("link", rd::toString(st.link));
    add("telemetry_mode", rd::toString(st.mode));
    add("count_sample_rate_hz", num(rate));
    add("fault_flags", join(rd::decodeFaultFlags(st.fault_flags)));
    add("motor_flags_ch1", join(rd::decodeMotorFlags(st.motor_flags[0])));
    add("motor_flags_ch2", join(rd::decodeMotorFlags(st.motor_flags[1])));
    add("battery_v", num(st.battery_v));
    add("internal_v", num(st.internal_v));
    add("v5_v", num(st.v5_v, 2));
    add("temp_mcu_c", num(st.temps[0], 0));
    add("temp_heatsink_1_c", num(st.temps[1], 0));
    add("temp_heatsink_2_c", num(st.temps[2], 0));
    add("motor_amps_ch1", num(st.amps[0]));
    add("motor_amps_ch2", num(st.amps[1]));
    add("motor_rpm_ch1", num(st.rpm[0], 0));
    add("motor_rpm_ch2", num(st.rpm[1], 0));
    add("lines", std::to_string(st.lines));
    add("bad_lines", std::to_string(st.bad_lines));
    add("nacks", std::to_string(st.nacks));
    add("reconnects", std::to_string(st.reconnects));
    add("odom_glitches", std::to_string(snap.glitches));
    add("cfg_mmod", std::to_string(st.info.mmod[0]) + "," + std::to_string(st.info.mmod[1]));
    add("cfg_mxrpm", std::to_string(st.info.mxrpm[0]) + "," + std::to_string(st.info.mxrpm[1]));
    add("cfg_eppr", std::to_string(st.info.eppr[0]) + "," + std::to_string(st.info.eppr[1]));
    add("cfg_rwd_ms", std::to_string(st.info.rwd));

    if (st.link == rd::LinkState::ConfigError) {
      raise(DiagnosticStatus::ERROR, "configuration rejected: " + st.message);
    } else if (st.link != rd::LinkState::Running) {
      raise(DiagnosticStatus::ERROR, std::string(rd::toString(st.link)) + ": " + st.message);
    } else {
      if (st.have_flags && st.fault_flags != 0) {
        raise(DiagnosticStatus::ERROR, "controller fault: " + join(rd::decodeFaultFlags(st.fault_flags)));
      }
      if (st.motor_flags[0] != 0 || st.motor_flags[1] != 0) {
        raise(DiagnosticStatus::WARN, "motor status: ch1 " + join(rd::decodeMotorFlags(st.motor_flags[0])) +
          ", ch2 " + join(rd::decodeMotorFlags(st.motor_flags[1])));
      }
      if (st.mode == rd::TelemetryMode::Poll) {
        raise(DiagnosticStatus::WARN, "telemetry in poll mode (stream unavailable)");
      }
      if (rate < 30.0 && span > 0.0) {
        raise(DiagnosticStatus::WARN, "low encoder sample rate " + num(rate) + " Hz");
      }
      if (st.nacks > last_diag_nacks_) {
        raise(DiagnosticStatus::WARN, "controller rejected commands (NACK)");
      }
    }
    last_diag_nacks_ = st.nacks;

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    arr.status.push_back(d);
    diag_pub_->publish(arr);

    if (std::isfinite(st.battery_v)) {
      sensor_msgs::msg::BatteryState b;
      b.header.stamp = arr.header.stamp;
      b.voltage = static_cast<float>(st.battery_v);
      b.current = b.charge = b.capacity = b.design_capacity = b.percentage = NAN;
      b.present = true;
      battery_pub_->publish(b);
    }
  }

  // ---------------------------------------------------------------- services
  void onResetOdom(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    {
      std::lock_guard<std::mutex> lk(odom_mutex_);
      odom_.reset();
    }
    res->success = true;
    res->message = "odometry reset";
  }

  void onEStop(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    cur_v_ = cur_w_ = 0.0;
    client_->stopMotors();
    res->success = client_->emergencyStop();
    res->message = res->success ? "emergency stop sent (!EX); clear with clear_faults" :
      "controller link is down";
  }

  void onClearFaults(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    cur_v_ = cur_w_ = 0.0;
    res->success = client_->clearFaults();
    res->message = res->success ? "emergency stop release sent (!MG)" : "controller link is down";
  }

  // ---- configuration
  rd::Geometry geom_;
  int left_ch_{2}, right_ch_{1};
  int left_motor_sign_{1}, right_motor_sign_{1}, left_enc_sign_{1}, right_enc_sign_{1};
  double max_motor_rpm_{600.0}, max_wheel_rad_s_{0.0};
  double max_linear_{0.5}, max_angular_{1.0};
  double lin_accel_{0.5}, lin_decel_{1.0}, ang_accel_{1.0}, ang_decel_{2.0};
  double cmd_timeout_{0.25};
  double ramp_override_max_{2.0}, ramp_override_timeout_{0.3};
  std::string odom_frame_, base_frame_, left_joint_, right_joint_;
  bool publish_tf_{true};
  std::vector<double> pose_cov_, twist_cov_;

  // ---- executor-thread state
  double cmd_v_{0.0}, cmd_w_{0.0}, cur_v_{0.0}, cur_w_{0.0};
  bool have_cmd_{false}, timeout_logged_{false}, fault_logged_{false};
  double ramp_request_{0.0};
  bool have_ramp_request_{false};
  steady::time_point ramp_request_time_;
  steady::time_point last_cmd_, last_tick_, last_diag_{steady::now()};
  std::uint64_t last_pub_seq_{0}, last_diag_samples_{0}, last_diag_nacks_{0};

  // ---- shared with the worker thread
  std::mutex odom_mutex_;
  rd::Odometry odom_;
  std::uint64_t odom_epoch_{0};

  std::unique_ptr<rd::RoboteqClient> client_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr ramp_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_, estop_srv_, clear_srv_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr control_timer_, diag_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<RoboteqNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("roboteq_driver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
