#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <vector>

#include "fake_roboteq.hpp"
#include "roboteq_driver/roboteq_client.hpp"

using namespace roboteq_driver;
using namespace std::chrono_literals;

namespace
{

ClientConfig config(const FakeRoboteq & fake)
{
  ClientConfig c;
  c.port = fake.path();
  c.max_motor_rpm = 1200.0;
  c.telemetry_timeout_s = 1.0;
  return c;
}

template<typename Pred>
bool waitFor(Pred pred, std::chrono::milliseconds timeout = 8000ms)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) {return true;}
    std::this_thread::sleep_for(10ms);
  }
  return pred();
}

struct Collector
{
  std::mutex m;
  std::vector<CountSample> samples;
  void operator()(const CountSample & s)
  {
    std::lock_guard<std::mutex> lk(m);
    samples.push_back(s);
  }
  std::vector<CountSample> get()
  {
    std::lock_guard<std::mutex> lk(m);
    return samples;
  }
};

bool running(const RoboteqClient & c) {return c.status().link == LinkState::Running;}

}  // namespace

TEST(Client, ConnectsVerifiesConfigAndStreams)
{
  FakeRoboteq fake;
  RoboteqClient client(config(fake));
  Collector col;
  client.setCountsCallback([&col](const CountSample & s) {col(s);});
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));

  Status st = client.status();
  EXPECT_EQ(st.mode, TelemetryMode::Stream);
  EXPECT_EQ(st.info.mxrpm[0], 2865);
  EXPECT_EQ(st.info.mmod[1], 1);
  EXPECT_EQ(st.info.eppr[0], 1024);
  EXPECT_EQ(st.info.rwd, 1000);

  const std::size_t before = col.get().size();
  std::this_thread::sleep_for(1000ms);
  const auto samples = col.get();
  const std::size_t n = samples.size() - before;
  EXPECT_GE(n, 60u) << "?C should arrive at roughly 100 Hz";
  EXPECT_LE(n, 140u);

  for (std::size_t i = 1; i < samples.size(); ++i) {
    ASSERT_GT(samples[i].stamp_ns, samples[i - 1].stamp_ns) << "stamps must increase";
  }

  st = client.status();
  EXPECT_NEAR(st.battery_v, 24.6, 1e-9);
  EXPECT_NEAR(st.internal_v, 13.5, 1e-9);
  EXPECT_NEAR(st.temps[0], 30.0, 1e-9);
  EXPECT_NEAR(st.temps[1], 31.0, 1e-9);
  EXPECT_TRUE(std::isnan(st.temps[2]));
  EXPECT_EQ(st.bad_lines, 0u);

  client.stop();
  EXPECT_TRUE(fake.received("!G 1 0"));
  EXPECT_TRUE(fake.received("!G 2 0"));
  EXPECT_TRUE(fake.received("#"));
}

TEST(Client, CommandedSpeedMovesCountersAtTheExpectedRate)
{
  FakeRoboteq fake;
  RoboteqClient client(config(fake));
  Collector col;
  client.setCountsCallback([&col](const CountSample & s) {col(s);});
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));

  ASSERT_TRUE(client.setMotorRpm(300.0, -300.0));
  std::this_thread::sleep_for(300ms);
  const auto a = col.get().back();
  std::this_thread::sleep_for(1000ms);
  const auto b = col.get().back();

  const double dt = (b.stamp_ns - a.stamp_ns) * 1e-9;
  ASSERT_GT(dt, 0.5);
  // Go mode quantises to 1/1000 of MXRPM: round(300/2865*1000)=105 -> 300.8 rpm
  const double expect = 300.79 / 60.0 * 4096.0;
  EXPECT_NEAR((b.counts[0] - a.counts[0]) / dt, expect, expect * 0.05);
  EXPECT_NEAR((b.counts[1] - a.counts[1]) / dt, -expect, expect * 0.05);
  client.stop();
}

TEST(Client, HardCapClampsEveryCommand)
{
  FakeRoboteq fake;
  RoboteqClient client(config(fake));
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));
  ASSERT_TRUE(client.setMotorRpm(5000.0, -5000.0));
  // 1200 rpm cap -> round(1200/2865*1000) = 419
  ASSERT_TRUE(waitFor([&] {return fake.received("!G 1 419") && fake.received("!G 2 -419");}, 2000ms));
  EXPECT_TRUE(client.setMotorRpm(NAN, 0.0));   // non-finite is treated as zero
  client.stop();
  EXPECT_FALSE(fake.received("!G 1 nan"));
}

TEST(Client, SpeedModeSendsRpmDirectly)
{
  FakeRoboteq fake;
  ClientConfig c = config(fake);
  c.command_mode = CommandMode::Speed;
  RoboteqClient client(c);
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));
  ASSERT_TRUE(client.setMotorRpm(123.4, -50.0));
  ASSERT_TRUE(waitFor([&] {return fake.received("!S 1 123") && fake.received("!S 2 -50");}, 2000ms));
  client.stop();
}

TEST(Client, RefusesToDriveWhenControllerIsNotInClosedLoopSpeed)
{
  FakeRoboteq::Options o;
  o.mmod = 0;   // open loop
  FakeRoboteq fake(o);
  ClientConfig c = config(fake);
  c.config_retry_period_s = 0.2;
  RoboteqClient client(c);
  client.start();
  ASSERT_TRUE(waitFor([&] {return client.status().link == LinkState::ConfigError;}));
  EXPECT_NE(client.status().message.find("MMOD"), std::string::npos);
  EXPECT_FALSE(client.setMotorRpm(300.0, 300.0));
  client.stop();
  for (const auto & cmd : fake.received()) {
    if (cmd.rfind("!G", 0) == 0) {
      EXPECT_TRUE(cmd == "!G 1 0" || cmd == "!G 2 0") << "non-zero command sent: " << cmd;
    }
  }
}

TEST(Client, RefusesWhenEncoderResolutionDiffersFromParameter)
{
  FakeRoboteq::Options o;
  o.eppr = 500;
  FakeRoboteq fake(o);
  RoboteqClient client(config(fake));
  client.start();
  ASSERT_TRUE(waitFor([&] {return client.status().link == LinkState::ConfigError;}));
  EXPECT_NE(client.status().message.find("EPPR"), std::string::npos);
  client.stop();
}

TEST(Client, FallsBackToPollingWhenStreamIsSilent)
{
  FakeRoboteq::Options o;
  o.stream_works = false;
  FakeRoboteq fake(o);
  RoboteqClient client(config(fake));
  Collector col;
  client.setCountsCallback([&col](const CountSample & s) {col(s);});
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));
  EXPECT_EQ(client.status().mode, TelemetryMode::Poll);

  const std::size_t before = col.get().size();
  std::this_thread::sleep_for(1000ms);
  const std::size_t n = col.get().size() - before;
  EXPECT_GE(n, 30u);
  client.stop();
}

TEST(Client, ReportsFaultFlagsAndEStopServices)
{
  FakeRoboteq fake;
  RoboteqClient client(config(fake));
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));

  ASSERT_TRUE(client.emergencyStop());
  ASSERT_TRUE(waitFor([&] {
      const Status s = client.status();
      return s.have_flags && (s.fault_flags & kFaultEStop);
    }, 3000ms));

  ASSERT_TRUE(client.clearFaults());
  ASSERT_TRUE(waitFor([&] {return client.status().fault_flags == 0;}, 3000ms));
  client.stop();
}

TEST(Client, DetectsLinkLossWithoutCrashing)
{
  auto fake = std::make_unique<FakeRoboteq>();
  ClientConfig c = config(*fake);
  c.reconnect_period_s = 0.2;
  RoboteqClient client(c);
  client.start();
  ASSERT_TRUE(waitFor([&] {return running(client);}));

  fake.reset();   // the "controller" vanishes
  ASSERT_TRUE(waitFor([&] {return client.status().link != LinkState::Running;}, 5000ms));
  EXPECT_GE(client.status().reconnects, 1u);
  EXPECT_FALSE(client.setMotorRpm(100.0, 100.0));
  client.stop();
}
