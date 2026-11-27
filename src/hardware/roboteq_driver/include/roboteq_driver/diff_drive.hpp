#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

#include "roboteq_driver/protocol.hpp"

namespace roboteq_driver
{

constexpr double kTwoPi = 6.283185307179586476925286766559;

struct Geometry
{
  double wheel_radius{0.10};    // m
  double track_width{0.50};     // m, centre to centre of the two wheels
  double gear_ratio{1.0};       // motor shaft revolutions per wheel revolution
  int encoder_ppr{1024};        // pulses per motor shaft revolution (EPPR); counter is x4

  double countsPerWheelRev() const {return 4.0 * encoder_ppr * gear_ratio;}
  double radPerCount() const {return kTwoPi / countsPerWheelRev();}
  double metersPerCount() const {return radPerCount() * wheel_radius;}
  /// Wheel angular velocity (rad/s) -> motor shaft RPM.
  double wheelRadToMotorRpm(double w) const {return w * 60.0 / kTwoPi * gear_ratio;}
};

struct WheelSpeeds
{
  double left{0.0};   // wheel angular velocity, rad/s
  double right{0.0};
};

inline WheelSpeeds twistToWheels(double v, double w, const Geometry & g)
{
  return {(v - w * g.track_width / 2.0) / g.wheel_radius,
    (v + w * g.track_width / 2.0) / g.wheel_radius};
}

/// Scales (v, w) jointly so no wheel exceeds max_wheel_rad_s; keeps the commanded curvature.
inline void saturateTwist(double & v, double & w, const Geometry & g, double max_wheel_rad_s)
{
  const WheelSpeeds ws = twistToWheels(v, w, g);
  const double peak = std::max(std::fabs(ws.left), std::fabs(ws.right));
  if (peak > max_wheel_rad_s && peak > 0.0) {
    const double k = max_wheel_rad_s / peak;
    v *= k;
    w *= k;
  }
}

/// Moves `current` toward `target`. Speeding up is limited by accel; slowing down or
/// reversing (always through zero first) by decel. Limits are per second.
inline double rampToward(double current, double target, double dt, double accel, double decel)
{
  if (current != 0.0 && current * target < 0.0) {
    const double step = std::min(std::fabs(current), decel * dt);
    return current - std::copysign(step, current);
  }
  const double rate = (std::fabs(target) < std::fabs(current)) ? decel : accel;
  const double step = rate * dt;
  const double diff = target - current;
  if (std::fabs(diff) <= step) {return target;}
  return current + std::copysign(step, diff);
}

/// Temporary ramp limit for short manoeuvres: while a request younger than timeout_s exists, the
/// configured limit is raised to it, never lowered and never above max_override. A stale, absent or
/// non-finite request leaves the configured limit, so a dead requester cannot keep the ramp raised.
inline double boostedRamp(
  double configured, double requested, double age_s, double timeout_s, double max_override)
{
  if (!(age_s <= timeout_s) || !std::isfinite(requested)) {return configured;}
  return std::max(configured, std::min(requested, max_override));
}

struct OdomSnapshot
{
  std::int64_t stamp_ns{0};
  std::uint64_t seq{0};         // number of accepted samples
  double x{0.0}, y{0.0}, yaw{0.0};
  double v{0.0}, w{0.0};        // body twist from the last sample interval
  double left_pos{0.0}, right_pos{0.0};   // accumulated wheel angle, rad
  double left_vel{0.0}, right_vel{0.0};   // wheel angular velocity, rad/s
  std::uint64_t glitches{0};    // rejected implausible jumps
};

/// Dead-reckoning from absolute encoder counters, one update per time-stamped sample pair.
/// Counters must already be mapped to left/right and sign-corrected.
class Odometry
{
public:
  Odometry() = default;
  Odometry(const Geometry & g, double glitch_speed_mps, double twist_window_s = 0.0)
  {
    configure(g, glitch_speed_mps, twist_window_s);
  }

  /// twist_window_s: the reported velocity is the average over (at least) this long a span, which
  /// removes the count-quantisation and time-stamp jitter of single 10 ms samples at the price
  /// of ~window/2 lag. 0 reports the raw per-sample velocity. The pose is never smoothed.
  void configure(const Geometry & g, double glitch_speed_mps, double twist_window_s = 0.0)
  {
    geom_ = g;
    glitch_speed_ = glitch_speed_mps;
    window_ns_ = static_cast<std::int64_t>(twist_window_s * 1e9);
    have_prev_ = false;
    hist_.clear();
  }

  /// Zero the pose; the next sample becomes the new counter baseline.
  void reset()
  {
    const std::uint64_t seq = snap_.seq;
    const std::uint64_t gl = snap_.glitches;
    snap_ = OdomSnapshot{};
    snap_.seq = seq;
    snap_.glitches = gl;
    s_cum_ = th_cum_ = 0.0;
    hist_.clear();
    have_prev_ = false;
  }

  /// Keep the pose but treat the next sample as a fresh counter baseline (counters may have
  /// been reset, e.g. after the controller rebooted).
  void rebaseline()
  {
    have_prev_ = false;
    hist_.clear();
  }

  /// Returns true if the sample advanced the odometry.
  bool update(std::int64_t stamp_ns, std::int32_t left_counts, std::int32_t right_counts)
  {
    if (!have_prev_) {
      prev_left_ = left_counts;
      prev_right_ = right_counts;
      prev_stamp_ = stamp_ns;
      have_prev_ = true;
      snap_.stamp_ns = stamp_ns;
      hist_.clear();
      hist_.push_back({stamp_ns, s_cum_, th_cum_, snap_.left_pos, snap_.right_pos});
      return false;
    }
    if (stamp_ns <= prev_stamp_) {return false;}

    const double dt = static_cast<double>(stamp_ns - prev_stamp_) * 1e-9;
    const double dlc = counterDelta(left_counts, prev_left_);
    const double drc = counterDelta(right_counts, prev_right_);
    const double dl = dlc * geom_.metersPerCount();
    const double dr = drc * geom_.metersPerCount();

    prev_left_ = left_counts;
    prev_right_ = right_counts;
    prev_stamp_ = stamp_ns;

    // A counter reset or a corrupted line shows up as an impossible wheel speed.
    if (glitch_speed_ > 0.0 &&
      std::max(std::fabs(dl), std::fabs(dr)) / dt > glitch_speed_)
    {
      ++snap_.glitches;
      snap_.stamp_ns = stamp_ns;
      hist_.clear();
      hist_.push_back({stamp_ns, s_cum_, th_cum_, snap_.left_pos, snap_.right_pos});
      return false;
    }

    const double ds = (dl + dr) / 2.0;
    const double dth = (dr - dl) / geom_.track_width;
    const double th = snap_.yaw;
    if (std::fabs(dth) > 1e-6) {
      const double r = ds / dth;
      snap_.x += r * (std::sin(th + dth) - std::sin(th));
      snap_.y -= r * (std::cos(th + dth) - std::cos(th));
    } else {
      snap_.x += ds * std::cos(th + dth / 2.0);
      snap_.y += ds * std::sin(th + dth / 2.0);
    }
    snap_.yaw = std::remainder(th + dth, kTwoPi);

    snap_.left_pos += dlc * geom_.radPerCount();
    snap_.right_pos += drc * geom_.radPerCount();
    s_cum_ += ds;
    th_cum_ += dth;
    snap_.stamp_ns = stamp_ns;
    ++snap_.seq;

    // Velocity over the newest history entry that is at least one window old (or, while the
    // history is still short, the oldest one).
    hist_.push_back({stamp_ns, s_cum_, th_cum_, snap_.left_pos, snap_.right_pos});
    while (hist_.size() > 2 && stamp_ns - hist_[1].t >= window_ns_) {hist_.pop_front();}
    const Entry & a = (window_ns_ > 0) ? hist_.front() : hist_[hist_.size() - 2];
    const double span = static_cast<double>(stamp_ns - a.t) * 1e-9;
    snap_.v = (s_cum_ - a.s) / span;
    snap_.w = (th_cum_ - a.th) / span;
    snap_.left_vel = (snap_.left_pos - a.lp) / span;
    snap_.right_vel = (snap_.right_pos - a.rp) / span;
    while (hist_.size() > 64) {hist_.pop_front();}
    return true;
  }

  const OdomSnapshot & snapshot() const {return snap_;}

private:
  struct Entry
  {
    std::int64_t t;
    double s, th, lp, rp;   // cumulative path length, unwrapped heading, wheel angles
  };

  Geometry geom_;
  double glitch_speed_{0.0};
  std::int64_t window_ns_{0};
  double s_cum_{0.0}, th_cum_{0.0};
  std::deque<Entry> hist_;
  bool have_prev_{false};
  std::int32_t prev_left_{0}, prev_right_{0};
  std::int64_t prev_stamp_{0};
  OdomSnapshot snap_;
};

}  // namespace roboteq_driver
