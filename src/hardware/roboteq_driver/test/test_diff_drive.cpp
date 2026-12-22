#include <gtest/gtest.h>

#include <climits>
#include <cmath>
#include <limits>
#include <vector>

#include "roboteq_driver/diff_drive.hpp"

using namespace roboteq_driver;

namespace
{

Geometry geom()
{
  Geometry g;
  g.wheel_radius = 0.10;
  g.track_width = 0.50;
  g.gear_ratio = 1.0;
  g.encoder_ppr = 1024;
  return g;
}

constexpr std::int64_t kMs = 1000000;

// Feeds `steps` equal increments that sum to the given total counts, 10 ms apart.
void drive(Odometry & o, std::int64_t & t, std::int32_t & l, std::int32_t & r,
  int total_l, int total_r, int steps)
{
  for (int i = 1; i <= steps; ++i) {
    const int dl = total_l * i / steps - total_l * (i - 1) / steps;
    const int dr = total_r * i / steps - total_r * (i - 1) / steps;
    l += dl;
    r += dr;
    t += 10 * kMs;
    o.update(t, l, r);
  }
}

}  // namespace

TEST(Geometry, CountsAndScales)
{
  const Geometry g = geom();
  EXPECT_DOUBLE_EQ(g.countsPerWheelRev(), 4096.0);
  EXPECT_NEAR(g.metersPerCount() * 4096.0, kTwoPi * 0.10, 1e-12);

  Geometry geared = g;
  geared.gear_ratio = 20.0;
  EXPECT_DOUBLE_EQ(geared.countsPerWheelRev(), 4096.0 * 20.0);
  // 1 wheel rev/s -> 60 wheel rpm -> 1200 motor rpm
  EXPECT_NEAR(geared.wheelRadToMotorRpm(kTwoPi), 1200.0, 1e-9);
}

TEST(Odometry, FirstSampleOnlySetsBaseline)
{
  Odometry o(geom(), 0.0);
  EXPECT_FALSE(o.update(1 * kMs, 5000, 5000));
  EXPECT_EQ(o.snapshot().seq, 0u);
  EXPECT_DOUBLE_EQ(o.snapshot().x, 0.0);
}

TEST(Odometry, StraightLine)
{
  Odometry o(geom(), 0.0);
  std::int64_t t = 0;
  std::int32_t l = 1000, r = -4000;     // arbitrary non-zero baseline
  o.update(t, l, r);
  drive(o, t, l, r, 4096, 4096, 100);   // exactly one wheel revolution in 1 s
  const auto s = o.snapshot();
  EXPECT_NEAR(s.x, kTwoPi * 0.10, 1e-9);
  EXPECT_NEAR(s.y, 0.0, 1e-12);
  EXPECT_NEAR(s.yaw, 0.0, 1e-12);
  EXPECT_NEAR(s.v, kTwoPi * 0.10, 1e-3);
  EXPECT_NEAR(s.w, 0.0, 1e-9);
  EXPECT_NEAR(s.left_pos, kTwoPi, 1e-9);
  EXPECT_NEAR(s.right_pos, kTwoPi, 1e-9);
  EXPECT_NEAR(s.left_vel, kTwoPi, 2e-2);   // last step is 41 of 40.96 counts: integer rounding
}

TEST(Odometry, RotateInPlaceQuarterTurn)
{
  Odometry o(geom(), 0.0);
  std::int64_t t = 0;
  std::int32_t l = 0, r = 0;
  o.update(t, l, r);
  // dth = (dr - dl) / track = pi/2  ->  dr = -dl = pi/4 * 0.5 m = 0.3927 m = 2560 counts
  drive(o, t, l, r, -2560, 2560, 100);
  const auto s = o.snapshot();
  EXPECT_NEAR(s.yaw, kTwoPi / 4.0, 1e-6);
  EXPECT_NEAR(s.x, 0.0, 1e-9);
  EXPECT_NEAR(s.y, 0.0, 1e-9);
}

TEST(Odometry, ArcMatchesAnalyticAndIsStepIndependent)
{
  // left 1 rev, right 2 revs: ds = 0.9425 m, dth = 1.2566 rad, R = 0.75 m
  const double dth = kTwoPi * 0.10 * (2.0 - 1.0) / 0.50;
  const double R = 0.75;
  for (int steps : {1, 7, 100}) {
    Odometry o(geom(), 0.0);
    std::int64_t t = 0;
    std::int32_t l = 0, r = 0;
    o.update(t, l, r);
    drive(o, t, l, r, 4096, 8192, steps);
    const auto s = o.snapshot();
    // One step is exact. With several steps the integer count split makes each step's arc
    // slightly different, so the path deviates by ~0.1 mm from the ideal constant-curvature arc.
    const double tol = (steps == 1) ? 1e-9 : 2e-4;
    EXPECT_NEAR(s.x, R * std::sin(dth), tol) << "steps=" << steps;
    EXPECT_NEAR(s.y, R * (1.0 - std::cos(dth)), tol) << "steps=" << steps;
    EXPECT_NEAR(s.yaw, dth, 1e-9) << "steps=" << steps;
  }
}

TEST(Odometry, ReverseMotion)
{
  Odometry o(geom(), 0.0);
  std::int64_t t = 0;
  std::int32_t l = 0, r = 0;
  o.update(t, l, r);
  drive(o, t, l, r, -4096, -4096, 50);
  EXPECT_NEAR(o.snapshot().x, -kTwoPi * 0.10, 1e-9);
  EXPECT_LT(o.snapshot().v, 0.0);
}

TEST(Odometry, CounterWrapIsTransparent)
{
  Odometry o(geom(), 10.0);
  std::int64_t t = 0;
  std::int32_t l = INT32_MAX - 1000, r = INT32_MAX - 1000;
  o.update(t, l, r);
  for (int i = 0; i < 10; ++i) {
    l = static_cast<std::int32_t>(static_cast<std::uint32_t>(l) + 200u);
    r = static_cast<std::int32_t>(static_cast<std::uint32_t>(r) + 200u);
    t += 100 * kMs;
    o.update(t, l, r);
  }
  EXPECT_LT(l, 0);   // really wrapped
  EXPECT_NEAR(o.snapshot().x, 2000 * geom().metersPerCount(), 1e-9);
  EXPECT_EQ(o.snapshot().glitches, 0u);
}

TEST(Odometry, RejectsImplausibleJumpAndRebaselines)
{
  Odometry o(geom(), 5.0);
  std::int64_t t = 0;
  o.update(t, 0, 0);
  t += 10 * kMs;
  o.update(t, 100, 100);
  const double x_before = o.snapshot().x;

  t += 10 * kMs;
  EXPECT_FALSE(o.update(t, 500000, 500000));      // ~77 m in 10 ms
  EXPECT_EQ(o.snapshot().glitches, 1u);
  EXPECT_DOUBLE_EQ(o.snapshot().x, x_before);

  t += 10 * kMs;
  EXPECT_TRUE(o.update(t, 500100, 500100));       // continues from the new baseline
  EXPECT_NEAR(o.snapshot().x, x_before + 100 * geom().metersPerCount(), 1e-12);
}

TEST(Odometry, IgnoresNonAdvancingTimestamps)
{
  Odometry o(geom(), 0.0);
  o.update(10 * kMs, 0, 0);
  EXPECT_FALSE(o.update(10 * kMs, 100, 100));
  EXPECT_FALSE(o.update(5 * kMs, 100, 100));
  EXPECT_EQ(o.snapshot().seq, 0u);
  EXPECT_TRUE(o.update(20 * kMs, 100, 100));
}

TEST(Odometry, RebaselineKeepsPoseResetClearsIt)
{
  Odometry o(geom(), 0.0);
  std::int64_t t = 0;
  std::int32_t l = 0, r = 0;
  o.update(t, l, r);
  drive(o, t, l, r, 4096, 4096, 10);
  const double x = o.snapshot().x;
  ASSERT_GT(x, 0.5);

  o.rebaseline();
  t += 10 * kMs;
  o.update(t, 0, 0);                               // counters restarted from zero
  EXPECT_DOUBLE_EQ(o.snapshot().x, x);

  o.reset();
  EXPECT_DOUBLE_EQ(o.snapshot().x, 0.0);
  EXPECT_DOUBLE_EQ(o.snapshot().yaw, 0.0);
}

TEST(Kinematics, TwistToWheelsAndSaturation)
{
  const Geometry g = geom();
  auto ws = twistToWheels(0.5, 0.0, g);
  EXPECT_NEAR(ws.left, 5.0, 1e-12);
  EXPECT_NEAR(ws.right, 5.0, 1e-12);

  ws = twistToWheels(0.0, 2.0, g);          // spin in place: 2 rad/s * 0.25 m / 0.1 m = 5 rad/s
  EXPECT_NEAR(ws.left, -5.0, 1e-12);
  EXPECT_NEAR(ws.right, 5.0, 1e-12);

  double v = 1.0, w = 2.0;
  const double ratio = v / w;
  saturateTwist(v, w, g, 5.0);
  const WheelSpeeds s = twistToWheels(v, w, g);
  EXPECT_NEAR(std::max(std::fabs(s.left), std::fabs(s.right)), 5.0, 1e-9);
  EXPECT_NEAR(v / w, ratio, 1e-12);          // curvature preserved

  double v2 = 0.1, w2 = 0.1;
  saturateTwist(v2, w2, g, 5.0);             // already within limits: untouched
  EXPECT_DOUBLE_EQ(v2, 0.1);
  EXPECT_DOUBLE_EQ(w2, 0.1);
}

TEST(Ramp, AccelDecelAndReversal)
{
  // speeding up is accel-limited
  EXPECT_NEAR(rampToward(0.0, 1.0, 0.1, 0.5, 2.0), 0.05, 1e-12);
  // slowing down is decel-limited
  EXPECT_NEAR(rampToward(1.0, 0.0, 0.1, 0.5, 2.0), 0.8, 1e-12);
  // reaches the target exactly without overshoot
  EXPECT_DOUBLE_EQ(rampToward(0.98, 1.0, 0.1, 0.5, 2.0), 1.0);
  EXPECT_DOUBLE_EQ(rampToward(0.1, 0.0, 0.1, 0.5, 2.0), 0.0);
  // reversal goes to zero first, at the decel rate, never straight through
  EXPECT_NEAR(rampToward(0.5, -0.5, 0.1, 0.5, 2.0), 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(rampToward(0.1, -0.5, 0.1, 0.5, 2.0), 0.0);
  EXPECT_NEAR(rampToward(0.0, -0.5, 0.1, 0.5, 2.0), -0.05, 1e-12);
  // magnitude shrinking on the negative side is a decel too
  EXPECT_NEAR(rampToward(-1.0, -0.5, 0.1, 0.5, 2.0), -0.8, 1e-12);
}

TEST(Ramp, OverrideRaisesLimitOnlyWhileFreshAndCapped)
{
  // fresh request raises the limit
  EXPECT_DOUBLE_EQ(boostedRamp(1.0, 2.0, 0.1, 0.3, 2.0), 2.0);
  // capped at the configured maximum, and never lowers the configured limit
  EXPECT_DOUBLE_EQ(boostedRamp(1.0, 9.0, 0.1, 0.3, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(boostedRamp(2.0, 0.5, 0.1, 0.3, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(boostedRamp(3.0, 4.0, 0.1, 0.3, 2.0), 3.0);
  // stale, absent or invalid request leaves the configured limit
  EXPECT_DOUBLE_EQ(boostedRamp(1.0, 2.0, 0.5, 0.3, 2.0), 1.0);
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(boostedRamp(1.0, 2.0, inf, 0.3, 2.0), 1.0);
  EXPECT_DOUBLE_EQ(boostedRamp(1.0, std::nan(""), 0.1, 0.3, 2.0), 1.0);
}

TEST(Odometry, TwistWindowRemovesQuantisationNoiseButNotTheMean)
{
  // 0.3 m/s = 19.53 counts per 10 ms: raw per-sample speed flips between 18 and 20 counts.
  auto run = [](double window, double & mean, double & sd) {
      Odometry o(geom(), 0.0, window);
      std::int64_t t = 0;
      o.update(t, 0, 0);
      std::vector<double> v;
      for (int i = 1; i <= 300; ++i) {
        t += 10 * kMs;
        const auto c = static_cast<std::int32_t>(std::floor(19.53125 * i));
        o.update(t, c, c);
        if (i > 20) {v.push_back(o.snapshot().v);}
      }
      mean = 0.0;
      for (double x : v) {mean += x;}
      mean /= v.size();
      sd = 0.0;
      for (double x : v) {sd += (x - mean) * (x - mean);}
      sd = std::sqrt(sd / v.size());
    };
  double mean_raw, sd_raw, mean_win, sd_win;
  run(0.0, mean_raw, sd_raw);
  run(0.05, mean_win, sd_win);
  EXPECT_NEAR(mean_raw, 0.3, 2e-3);
  EXPECT_NEAR(mean_win, 0.3, 2e-3);
  EXPECT_LT(sd_win, 0.4 * sd_raw);
}

TEST(Odometry, TwistWindowStillSettlesToZeroQuickly)
{
  Odometry o(geom(), 0.0, 0.05);
  std::int64_t t = 0;
  std::int32_t c = 0;
  o.update(t, c, c);
  for (int i = 0; i < 50; ++i) {t += 10 * kMs; c += 20; o.update(t, c, c);}
  ASSERT_GT(o.snapshot().v, 0.25);
  for (int i = 0; i < 6; ++i) {t += 10 * kMs; o.update(t, c, c);}   // stopped for 60 ms
  EXPECT_NEAR(o.snapshot().v, 0.0, 1e-9);
}

TEST(Odometry, TwistWindowAfterRebaselineDoesNotSpikeAndTurnsCorrectly)
{
  Odometry o(geom(), 0.0, 0.05);
  std::int64_t t = 0;
  std::int32_t l = 0, r = 0;
  o.update(t, l, r);
  // spin at 1 rad/s: wheel speeds -/+0.25 m/s -> 16.3 counts per 10 ms
  for (int i = 1; i <= 100; ++i) {
    t += 10 * kMs;
    l = -static_cast<std::int32_t>(std::floor(16.2976 * i));
    r = static_cast<std::int32_t>(std::floor(16.2976 * i));
    o.update(t, l, r);
  }
  EXPECT_NEAR(o.snapshot().w, 1.0, 0.02);
  EXPECT_NEAR(o.snapshot().v, 0.0, 1e-9);

  o.rebaseline();
  t += 2000 * kMs;                       // reconnect gap, counters restarted
  o.update(t, 0, 0);
  t += 10 * kMs;
  o.update(t, 0, 0);
  EXPECT_NEAR(o.snapshot().w, 0.0, 1e-9);
}
