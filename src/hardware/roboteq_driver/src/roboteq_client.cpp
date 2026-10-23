#include "roboteq_driver/roboteq_client.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <thread>

namespace roboteq_driver
{

namespace
{

using std::chrono::steady_clock;

// One Query History entry is executed per interval, round-robin over the 16-entry buffer.
// ?C fills every second slot (~100 Hz at 5 ms): it is the odometry input. The rest share the
// remaining slots (~37 Hz speed, ~12 Hz each for status values).
const char * const kStreamQueries[16] = {
  "C", "S", "C", "FM", "C", "S", "C", "A", "C", "S", "C", "FF", "C", "V", "C", "T"};

}  // namespace

const char * toString(LinkState s)
{
  switch (s) {
    case LinkState::Disconnected: return "Disconnected";
    case LinkState::Connecting: return "Connecting";
    case LinkState::ConfigError: return "ConfigError";
    case LinkState::Running: return "Running";
  }
  return "?";
}

const char * toString(TelemetryMode m)
{
  switch (m) {
    case TelemetryMode::None: return "none";
    case TelemetryMode::Stream: return "stream";
    case TelemetryMode::Poll: return "poll";
  }
  return "?";
}

RoboteqClient::RoboteqClient(ClientConfig cfg)
: cfg_(std::move(cfg))
{
  byte_ns_ = 10.0 * 1e9 / cfg_.baud;   // 8N1: ten bits per byte on the wire
}

RoboteqClient::~RoboteqClient() {stop();}

void RoboteqClient::start()
{
  if (thread_.joinable()) {return;}
  stop_ = false;
  thread_ = std::thread(&RoboteqClient::run, this);
}

void RoboteqClient::stop()
{
  stop_ = true;
  if (thread_.joinable()) {thread_.join();}
}

Status RoboteqClient::status() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return status_;
}

std::int64_t RoboteqClient::now() const
{
  if (cfg_.clock) {return cfg_.clock();}
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

void RoboteqClient::log(LogLevel l, const std::string & m) const
{
  if (cfg_.log) {cfg_.log(l, m);}
}

void RoboteqClient::setState(LinkState s, const std::string & msg)
{
  {
    std::lock_guard<std::mutex> lk(mutex_);
    status_.link = s;
    status_.message = msg;
    if (s != LinkState::Running) {status_.mode = TelemetryMode::None;}
  }
  running_ = (s == LinkState::Running);
}

void RoboteqClient::sleepFor(double seconds)
{
  const auto end = steady_clock::now() + std::chrono::duration<double>(seconds);
  while (!stop_ && steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

// ---------------------------------------------------------------- commands

std::string RoboteqClient::motorCommands(double rpm1, double rpm2) const
{
  const double rpm[2] = {rpm1, rpm2};
  ControllerInfo info;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    info = status_.info;
  }
  std::ostringstream os;
  for (int i = 0; i < 2; ++i) {
    double r = std::isfinite(rpm[i]) ? rpm[i] : 0.0;
    r = std::max(-cfg_.max_motor_rpm, std::min(cfg_.max_motor_rpm, r));
    if (cfg_.command_mode == CommandMode::Go && info.mxrpm[i] > 0) {
      long v = std::lround(r / info.mxrpm[i] * 1000.0);
      v = std::max(-1000L, std::min(1000L, v));
      os << "!G " << (i + 1) << ' ' << v << '\r';
    } else {
      os << "!S " << (i + 1) << ' ' << std::lround(r) << '\r';
    }
  }
  return os.str();
}

void RoboteqClient::sendRaw(const std::string & s)
{
  std::lock_guard<std::mutex> lk(write_mutex_);
  if (!port_.isOpen()) {throw std::runtime_error("serial port not open");}
  port_.write(s);
}

bool RoboteqClient::sendGuarded(const std::string & s)
{
  try {
    sendRaw(s);
    return true;
  } catch (const std::exception & e) {
    // Only a failure on an open port is a link fault; a closed port is already being handled.
    bool open;
    {
      std::lock_guard<std::mutex> lk(write_mutex_);
      open = port_.isOpen();
    }
    if (open) {
      io_error_ = true;
      log(LogLevel::Warn, std::string("serial write failed: ") + e.what());
    }
    return false;
  }
}

bool RoboteqClient::setMotorRpm(double rpm_ch1, double rpm_ch2)
{
  if (!running_) {return false;}
  return sendGuarded(motorCommands(rpm_ch1, rpm_ch2));
}

bool RoboteqClient::stopMotors()
{
  // Always plain zero, in whichever form the active command mode uses.
  return sendGuarded(motorCommands(0.0, 0.0));
}

bool RoboteqClient::emergencyStop()
{
  if (!running_) {return false;}
  return sendGuarded("!EX\r");
}

bool RoboteqClient::clearFaults()
{
  if (!running_) {return false;}
  return sendGuarded("!MG\r");
}

// ---------------------------------------------------------------- worker thread

void RoboteqClient::run()
{
  while (!stop_) {
    try {
      connectAndVerify();
      startTelemetry();
      setState(LinkState::Running);
      log(LogLevel::Info, std::string("controller link up, telemetry: ") + toString(mode_));
      last_error_.clear();
      readLoop();
    } catch (const ConfigError & e) {
      log(LogLevel::Error, std::string("controller configuration rejected: ") + e.what());
      shutdownPort();
      setState(LinkState::ConfigError, e.what());
      sleepFor(cfg_.config_retry_period_s);
    } catch (const std::exception & e) {
      if (stop_) {break;}
      // A controller that stays away would otherwise log every retry: repeat only now and then.
      if (e.what() != last_error_ || ++error_repeats_ % 30 == 0) {
        log(LogLevel::Warn, std::string("controller link lost: ") + e.what());
        last_error_ = e.what();
        error_repeats_ = 0;
      }
      closePort();
      {
        std::lock_guard<std::mutex> lk(mutex_);
        ++status_.reconnects;
      }
      setState(LinkState::Disconnected, e.what());
      sleepFor(cfg_.reconnect_period_s);
    }
  }
  shutdownPort();
  setState(LinkState::Disconnected, "stopped");
}

void RoboteqClient::closePort()
{
  std::lock_guard<std::mutex> lk(write_mutex_);
  port_.close();
}

void RoboteqClient::shutdownPort()
{
  running_ = false;
  bool open;
  {
    std::lock_guard<std::mutex> lk(write_mutex_);
    open = port_.isOpen();
  }
  if (open) {
    try {
      sendRaw("#\r");
      for (int i = 0; i < 3; ++i) {
        sendRaw(motorCommands(0.0, 0.0));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    } catch (const std::exception &) {
      // port already gone; the controller's own watchdog stops the motors
    }
  }
  closePort();
}

std::optional<std::int64_t> RoboteqClient::queryConfig(
  const std::string & cmd, const std::string & name)
{
  for (int attempt = 0; attempt < 3 && !stop_; ++attempt) {
    sendRaw(cmd + "\r");
    const auto deadline = steady_clock::now() + std::chrono::milliseconds(300);
    while (steady_clock::now() < deadline && !stop_) {
      std::uint8_t tmp[256];
      const std::size_t n = port_.read(tmp, sizeof tmp, 20);
      rx_buf_.append(reinterpret_cast<const char *>(tmp), n);
      std::size_t start = 0;
      while (true) {
        const std::size_t idx = rx_buf_.find_first_of("\r\n", start);
        if (idx == std::string::npos) {break;}
        const ParsedLine p = parseLine(std::string_view(rx_buf_).substr(start, idx - start));
        start = idx + 1;
        if (p.kind == LineKind::Reply && p.reply.name == name && !p.reply.values.empty()) {
          rx_buf_.erase(0, start);
          return p.reply.values[0];
        }
      }
      rx_buf_.erase(0, start);
      if (rx_buf_.size() > 256) {rx_buf_.clear();}
    }
  }
  return std::nullopt;
}

void RoboteqClient::connectAndVerify()
{
  setState(LinkState::Connecting);
  rx_buf_.clear();
  io_error_ = false;
  stale_restarts_ = 0;
  ++epoch_;
  {
    std::lock_guard<std::mutex> lk(write_mutex_);
    port_.open(cfg_.port, cfg_.baud);
  }
  for (const auto & o : otherPortOpeners(cfg_.port)) {
    log(LogLevel::Warn, "serial port is also open in pid " + std::to_string(o.first) + " (" +
      o.second + "): two readers on one port steal each other's replies; stop it first");
  }
  sleepFor(0.1);
  sendRaw("\r");                 // resynchronise the line parser
  sleepFor(0.03);
  sendRaw("^ECHOF 1\r");         // echo off (RAM only, not persistent)
  sleepFor(0.03);
  sendRaw("#\r");                // stop a stream left by a previous session
  sleepFor(0.03);
  sendRaw("# C\r");              // clear history buffer
  sleepFor(0.1);
  port_.flushInput();
  rx_buf_.clear();

  ControllerInfo info;
  for (int ch = 1; ch <= 2; ++ch) {
    const std::string c = std::to_string(ch);
    const auto mmod = queryConfig("~MMOD " + c, "MMOD");
    if (!mmod) {throw std::runtime_error("no reply from controller (~MMOD " + c + ")");}
    const auto mxrpm = queryConfig("~MXRPM " + c, "MXRPM");
    const auto eppr = queryConfig("~EPPR " + c, "EPPR");
    if (!mxrpm || !eppr) {throw std::runtime_error("controller configuration query timed out");}
    info.mmod[ch - 1] = static_cast<int>(*mmod);
    info.mxrpm[ch - 1] = static_cast<int>(*mxrpm);
    info.eppr[ch - 1] = static_cast<int>(*eppr);
  }
  if (const auto rwd = queryConfig("~RWD", "RWD")) {info.rwd = static_cast<int>(*rwd);}

  {
    std::lock_guard<std::mutex> lk(mutex_);
    status_.info = info;
  }

  for (int i = 0; i < 2; ++i) {
    const std::string ch = "channel " + std::to_string(i + 1);
    if (cfg_.require_closed_loop_speed && info.mmod[i] != 1) {
      throw ConfigError(ch + ": MMOD=" + std::to_string(info.mmod[i]) +
              ", closed-loop speed (1) required");
    }
    if (info.mxrpm[i] <= 0) {
      throw ConfigError(ch + ": MXRPM=" + std::to_string(info.mxrpm[i]) + " is invalid");
    }
    if (cfg_.expected_encoder_ppr > 0 && std::abs(info.eppr[i]) != cfg_.expected_encoder_ppr) {
      throw ConfigError(ch + ": EPPR=" + std::to_string(info.eppr[i]) + ", expected " +
              std::to_string(cfg_.expected_encoder_ppr));
    }
  }
  if (info.rwd == 0) {
    log(LogLevel::Warn, "controller serial watchdog (RWD) is disabled; the node's own "
      "cmd_vel timeout is the only stop on a link loss");
  }
}

void RoboteqClient::startStream()
{
  sendRaw("#\r");
  sleepFor(0.05);
  sendRaw("# C\r");
  sleepFor(0.05);
  // Typing a query both stores it in the history buffer and executes it once. Those one-shot
  // replies arrive in a burst, so they must neither count as proof that the stream runs nor be
  // emitted as odometry samples with burst-distorted time stamps.
  suppress_counts_ = true;
  for (const char * q : kStreamQueries) {
    sendRaw(std::string("?") + q + "\r");
    sleepFor(0.02);
  }
  const auto drain_end = steady_clock::now() + std::chrono::milliseconds(300);
  while (!stop_ && steady_clock::now() < drain_end && readOnce(30)) {}
  suppress_counts_ = false;
  got_counts_ = false;
  sendRaw("# " + std::to_string(cfg_.stream_interval_ms) + "\r");
}

void RoboteqClient::startPoll()
{
  sendRaw("#\r");
  sleepFor(0.05);
  sendRaw("# C\r");
  poll_round_ = 0;
  next_poll_ = steady_clock::now();
}

void RoboteqClient::startTelemetry()
{
  got_counts_ = false;
  rx_buf_.clear();

  auto setMode = [this](TelemetryMode m) {
      mode_ = m;
      std::lock_guard<std::mutex> lk(mutex_);
      status_.mode = m;
    };

  if (!cfg_.force_poll) {
    startStream();
    setMode(TelemetryMode::Stream);
    const auto deadline = steady_clock::now() + std::chrono::milliseconds(1500);
    while (steady_clock::now() < deadline && !got_counts_ && !stop_) {
      readOnce(20);
    }
    if (got_counts_) {
      last_counts_steady_ = steady_clock::now();
      return;
    }
    log(LogLevel::Warn, "no stream data from the controller, falling back to polling");
  }
  startPoll();
  setMode(TelemetryMode::Poll);
  last_counts_steady_ = steady_clock::now();
}

bool RoboteqClient::readOnce(int timeout_ms)
{
  std::uint8_t tmp[512];
  const std::size_t n = port_.read(tmp, sizeof tmp, timeout_ms);
  if (n == 0) {return false;}
  const std::int64_t t_rx = now();
  rx_buf_.append(reinterpret_cast<const char *>(tmp), n);
  processBuffer(t_rx);
  return true;
}

void RoboteqClient::readLoop()
{
  while (!stop_) {
    if (io_error_) {throw std::runtime_error("serial write failed");}
    readOnce(10);
    pollIfDue();
    staleCheck();
  }
}

void RoboteqClient::processBuffer(std::int64_t t_rx_ns)
{
  std::size_t start = 0;
  while (true) {
    const std::size_t idx = rx_buf_.find_first_of("\r\n", start);
    if (idx == std::string::npos) {break;}
    // Bytes queued behind this line arrived later: back-date the line by their wire time.
    const std::size_t behind = rx_buf_.size() - (idx + 1);
    const std::int64_t t_end = t_rx_ns - static_cast<std::int64_t>(behind * byte_ns_);
    handleLine(rx_buf_.substr(start, idx - start), t_end);
    start = idx + 1;
  }
  rx_buf_.erase(0, start);
  if (rx_buf_.size() > 256) {rx_buf_.clear();}   // no terminator in sight: garbage
}

void RoboteqClient::handleLine(const std::string & line, std::int64_t t_line_end_ns)
{
  const ParsedLine p = parseLine(line);
  if (p.kind == LineKind::Empty) {return;}

  std::optional<CountSample> sample;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    ++status_.lines;
    switch (p.kind) {
      case LineKind::Ack: ++status_.acks; return;
      case LineKind::Nack: ++status_.nacks; return;
      case LineKind::Junk: ++status_.bad_lines; return;
      default: break;
    }
    const std::string & n = p.reply.name;
    const auto & v = p.reply.values;
    if (n == "C" && v.size() >= 2) {
      if (suppress_counts_) {return;}
      // The controller latched the counters when it began transmitting this line.
      CountSample s;
      s.stamp_ns = t_line_end_ns - static_cast<std::int64_t>((line.size() + 1) * byte_ns_) -
        static_cast<std::int64_t>(cfg_.stamp_latency_s * 1e9);
      s.link_epoch = epoch_;
      s.counts[0] = static_cast<std::int32_t>(v[0]);
      s.counts[1] = static_cast<std::int32_t>(v[1]);
      ++status_.count_samples;
      sample = s;
    } else if (n == "S" && v.size() >= 2) {
      status_.rpm = {static_cast<double>(v[0]), static_cast<double>(v[1])};
    } else if (n == "A" && v.size() >= 2) {
      status_.amps = {v[0] / 10.0, v[1] / 10.0};
    } else if (n == "V" && v.size() >= 3) {
      status_.internal_v = v[0] / 10.0;
      status_.battery_v = v[1] / 10.0;
      status_.v5_v = v[2] / 1000.0;
    } else if (n == "T" && !v.empty()) {
      // Sensor 1 is the MCU, the rest are heatsink sensors. The SBL2360T reports two values.
      for (std::size_t i = 0; i < status_.temps.size(); ++i) {
        status_.temps[i] = i < v.size() ? static_cast<double>(v[i]) : NAN;
      }
    } else if (n == "FF" && !v.empty()) {
      status_.fault_flags = static_cast<std::uint32_t>(v[0]);
      status_.have_flags = true;
    } else if (n == "FM" && v.size() >= 2) {
      status_.motor_flags = {static_cast<std::uint32_t>(v[0]), static_cast<std::uint32_t>(v[1])};
    }
  }

  if (sample) {
    got_counts_ = true;
    stale_restarts_ = 0;
    last_counts_steady_ = steady_clock::now();
    if (counts_cb_) {counts_cb_(*sample);}
  }
}

void RoboteqClient::pollIfDue()
{
  if (mode_ != TelemetryMode::Poll) {return;}
  const auto t = steady_clock::now();
  if (t < next_poll_) {return;}
  next_poll_ = t + std::chrono::microseconds(1000000 / std::max(1, cfg_.poll_hz));
  std::string q = "?C\r?S\r";
  if (poll_round_++ % std::max(1, cfg_.poll_hz / 5) == 0) {q += "?A\r?FM\r?FF\r?V\r?T\r";}
  sendRaw(q);
}

void RoboteqClient::staleCheck()
{
  if (mode_ == TelemetryMode::None) {return;}
  const double age = std::chrono::duration<double>(steady_clock::now() - last_counts_steady_).count();
  if (age < cfg_.telemetry_timeout_s) {return;}
  if (stale_restarts_ < 1) {
    ++stale_restarts_;
    log(LogLevel::Warn, "encoder telemetry stalled, restarting it");
    startTelemetry();
    return;
  }
  throw std::runtime_error("encoder telemetry timeout");
}

}  // namespace roboteq_driver
