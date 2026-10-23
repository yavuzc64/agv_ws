#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include "roboteq_driver/protocol.hpp"
#include "roboteq_driver/serial_port.hpp"

namespace roboteq_driver
{

enum class LinkState { Disconnected, Connecting, ConfigError, Running };
enum class TelemetryMode { None, Stream, Poll };
/// Go: "!G ch v" (v = 1/1000 of MXRPM, the form used by the tested scripts).
/// Speed: "!S ch rpm" (direct motor shaft RPM, finer resolution).
enum class CommandMode { Go, Speed };
enum class LogLevel { Info, Warn, Error };

const char * toString(LinkState s);
const char * toString(TelemetryMode m);

struct ClientConfig
{
  std::string port{"/dev/agv_motor_driver"};
  int baud{115200};
  CommandMode command_mode{CommandMode::Go};
  double max_motor_rpm{1200.0};          // hard cap applied to every command, last line of defence
  int stream_interval_ms{5};             // Query History period; one history entry per tick
  bool force_poll{false};
  int poll_hz{50};
  int expected_encoder_ppr{1024};        // refuse to run if EPPR differs; 0 disables the check
  bool require_closed_loop_speed{true};  // refuse to run unless MMOD == 1 on both channels
  double stamp_latency_s{0.0};           // extra constant offset subtracted from sample stamps
  double telemetry_timeout_s{0.5};
  double reconnect_period_s{1.0};
  double config_retry_period_s{5.0};
  std::function<std::int64_t()> clock;   // nanosecond time source; default system_clock
  std::function<void(LogLevel, const std::string &)> log;
};

struct ControllerInfo
{
  std::array<int, 2> mmod{};
  std::array<int, 2> mxrpm{};
  std::array<int, 2> eppr{};
  int rwd{-1};
};

/// Both encoder counters from one ?C reply, i.e. latched at the same instant.
struct CountSample
{
  std::int64_t stamp_ns{0};   // estimated moment the controller latched the counters
  std::uint64_t link_epoch{0};  // increments on every (re)connect: counters may have been reset
  std::int32_t counts[2]{0, 0};
};

struct Status
{
  LinkState link{LinkState::Disconnected};
  TelemetryMode mode{TelemetryMode::None};
  std::string message;
  ControllerInfo info;
  std::array<double, 2> rpm{NAN, NAN};
  std::array<double, 2> amps{NAN, NAN};
  double battery_v{NAN};
  double internal_v{NAN};
  double v5_v{NAN};
  std::array<double, 3> temps{NAN, NAN, NAN};   // MCU, then heatsink sensors; NaN if absent
  std::uint32_t fault_flags{0};
  std::array<std::uint32_t, 2> motor_flags{0, 0};
  bool have_flags{false};
  std::uint64_t lines{0}, bad_lines{0}, acks{0}, nacks{0}, reconnects{0}, count_samples{0};
};

/// Owns the serial link on a worker thread: connects, verifies the controller configuration,
/// starts telemetry, parses replies, and reconnects after any failure. Motor commands may be
/// issued from any thread.
class RoboteqClient
{
public:
  using CountsCallback = std::function<void(const CountSample &)>;

  explicit RoboteqClient(ClientConfig cfg);
  ~RoboteqClient();

  /// Called on the worker thread for every counter sample. Set before start().
  void setCountsCallback(CountsCallback cb) {counts_cb_ = std::move(cb);}

  void start();
  void stop();

  Status status() const;

  /// Motor shaft RPM per channel (index 0 = channel 1). False if the link is not Running.
  bool setMotorRpm(double rpm_ch1, double rpm_ch2);
  /// Zero command on both channels. Works whenever the port is open.
  bool stopMotors();
  bool emergencyStop();   // !EX
  bool clearFaults();     // !MG

private:
  struct ConfigError : std::runtime_error
  {
    using std::runtime_error::runtime_error;
  };

  void run();
  void connectAndVerify();
  void startTelemetry();
  void startStream();
  void startPoll();
  void readLoop();
  bool readOnce(int timeout_ms);
  void processBuffer(std::int64_t t_rx_ns);
  void handleLine(const std::string & line, std::int64_t t_line_end_ns);
  void pollIfDue();
  void staleCheck();
  std::optional<std::int64_t> queryConfig(const std::string & cmd, const std::string & name);
  void shutdownPort();
  void closePort();

  void sendRaw(const std::string & s);          // throws
  bool sendGuarded(const std::string & s);      // swallows errors, flags io_error_
  std::string motorCommands(double rpm1, double rpm2) const;
  void setState(LinkState s, const std::string & msg = "");
  void sleepFor(double seconds);
  void log(LogLevel l, const std::string & m) const;
  std::int64_t now() const;

  ClientConfig cfg_;
  CountsCallback counts_cb_;

  SerialPort port_;
  mutable std::mutex write_mutex_;   // guards port_ open/close/write
  mutable std::mutex mutex_;         // guards status_
  Status status_;

  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> io_error_{false};
  std::atomic<bool> running_{false};

  // worker-thread state
  std::string rx_buf_;
  double byte_ns_{0.0};
  bool got_counts_{false};
  bool suppress_counts_{false};
  std::chrono::steady_clock::time_point last_counts_steady_;
  std::chrono::steady_clock::time_point next_poll_;
  std::uint64_t poll_round_{0};
  int stale_restarts_{0};
  std::uint64_t epoch_{0};
  std::string last_error_;
  int error_repeats_{0};
  TelemetryMode mode_{TelemetryMode::None};
};

}  // namespace roboteq_driver
