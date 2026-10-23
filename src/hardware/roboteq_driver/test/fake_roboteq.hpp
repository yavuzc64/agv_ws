#pragma once

// A minimal Roboteq SBL2360T look-alike on a pseudo-terminal, enough to exercise the client:
// ASCII command parsing, Query History streaming (# nn), config queries, !G/!S/!EX/!MG, and
// encoder counters that integrate the commanded speed (4096 counts per motor revolution).

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

struct FakeRoboteqOptions
{
  int mmod{1};
  int mxrpm{2865};
  int eppr{1024};
  int rwd{1000};
  bool stream_works{true};
};

class FakeRoboteq
{
public:
  using Options = FakeRoboteqOptions;

  explicit FakeRoboteq(Options o = Options())
  : opt_(o)
  {
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) {
      throw std::runtime_error("cannot create pty");
    }
    slave_path_ = ptsname(master_);
    termios tio{};
    tcgetattr(master_, &tio);
    cfmakeraw(&tio);
    tcsetattr(master_, TCSANOW, &tio);
    thread_ = std::thread(&FakeRoboteq::loop, this);
  }

  ~FakeRoboteq()
  {
    stop_ = true;
    if (thread_.joinable()) {thread_.join();}
    ::close(master_);
  }

  const std::string & path() const {return slave_path_;}

  std::vector<std::string> received() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return received_;
  }

  bool received(const std::string & cmd) const
  {
    for (const auto & c : received()) {if (c == cmd) {return true;}}
    return false;
  }

  void setFault(unsigned flags)
  {
    std::lock_guard<std::mutex> lk(m_);
    fault_ = flags;
  }

  std::int32_t counts(int ch) const
  {
    std::lock_guard<std::mutex> lk(m_);
    return static_cast<std::int32_t>(static_cast<std::int64_t>(cnt_[ch]));
  }

private:
  void send(const std::string & s)
  {
    std::size_t off = 0;
    while (off < s.size()) {
      const ssize_t k = ::write(master_, s.data() + off, s.size() - off);
      if (k <= 0) {return;}
      off += static_cast<std::size_t>(k);
    }
  }

  std::string queryReply(const std::string & name)   // m_ held
  {
    std::ostringstream os;
    if (name == "C") {
      os << "C=" << static_cast<std::int32_t>(static_cast<std::int64_t>(cnt_[0])) << ':'
         << static_cast<std::int32_t>(static_cast<std::int64_t>(cnt_[1]));
    } else if (name == "S") {
      os << "S=" << static_cast<long>(std::lround(rpm_[0])) << ':'
         << static_cast<long>(std::lround(rpm_[1]));
    } else if (name == "A") {
      os << "A=0:0";
    } else if (name == "FM") {
      os << "FM=0:0";
    } else if (name == "FF") {
      os << "FF=" << fault_;
    } else if (name == "V") {
      os << "V=135:246:4730";
    } else if (name == "T") {
      os << "T=30:31";   // the real SBL2360T returns two values
    } else {
      return "";
    }
    os << '\r';
    return os.str();
  }

  void handle(const std::string & line)   // m_ held
  {
    if (line.empty()) {return;}
    received_.push_back(line);
    std::istringstream is(line.substr(1));
    std::string a, b;
    is >> a >> b;
    const char kind = line[0];
    if (line == "^ECHOF 1") {
      send("+\r");
    } else if (line == "#") {
      auto_ms_ = 0;
    } else if (line == "# C") {
      auto_ms_ = 0;
      history_.clear();
    } else if (kind == '#') {
      if (opt_.stream_works) {
        auto_ms_ = std::stoi(line.substr(1));
        next_auto_ = std::chrono::steady_clock::now();
      }
    } else if (kind == '?') {
      const std::string r = queryReply(a);
      if (!r.empty()) {
        history_.push_back(a);
        if (history_.size() > 16) {history_.erase(history_.begin());}
        send(r);
      } else {
        send("-\r");
      }
    } else if (kind == '~') {
      if (a == "MMOD") {send("MMOD=" + std::to_string(opt_.mmod) + "\r");}
      else if (a == "MXRPM") {send("MXRPM=" + std::to_string(opt_.mxrpm) + "\r");}
      else if (a == "EPPR") {send("EPPR=" + std::to_string(opt_.eppr) + "\r");}
      else if (a == "RWD") {send("RWD=" + std::to_string(opt_.rwd) + "\r");}
      else {send("-\r");}
    } else if (line == "!EX") {
      fault_ |= 16u;
      rpm_[0] = rpm_[1] = 0.0;
      send("+\r");
    } else if (line == "!MG") {
      fault_ = 0;
      send("+\r");
    } else if (kind == '!' && (line[1] == 'G' || line[1] == 'S')) {
      std::istringstream args(line.substr(2));
      int ch = 0;
      double v = 0.0;
      args >> ch >> v;
      if (ch >= 1 && ch <= 2 && fault_ == 0) {
        rpm_[ch - 1] = (line[1] == 'G') ? v / 1000.0 * opt_.mxrpm : v;
      }
      send("+\r");
    } else {
      send("-\r");
    }
  }

  void loop()
  {
    std::string buf;
    auto last = std::chrono::steady_clock::now();
    while (!stop_) {
      pollfd p{master_, POLLIN, 0};
      if (::poll(&p, 1, 1) > 0 && (p.revents & POLLIN)) {
        char tmp[256];
        const ssize_t n = ::read(master_, tmp, sizeof tmp);
        if (n > 0) {buf.append(tmp, static_cast<std::size_t>(n));}
      }
      std::lock_guard<std::mutex> lk(m_);
      const auto now = std::chrono::steady_clock::now();
      const double dt = std::chrono::duration<double>(now - last).count();
      last = now;
      for (int i = 0; i < 2; ++i) {cnt_[i] += rpm_[i] / 60.0 * 4096.0 * dt;}

      std::size_t start = 0;
      while (true) {
        const std::size_t idx = buf.find('\r', start);
        if (idx == std::string::npos) {break;}
        handle(buf.substr(start, idx - start));
        start = idx + 1;
      }
      buf.erase(0, start);

      if (auto_ms_ > 0 && !history_.empty() && now >= next_auto_) {
        next_auto_ = now + std::chrono::milliseconds(auto_ms_);
        send(queryReply(history_[auto_idx_++ % history_.size()]));
      }
    }
  }

  Options opt_;
  int master_{-1};
  std::string slave_path_;
  std::thread thread_;
  std::atomic<bool> stop_{false};

  mutable std::mutex m_;
  std::vector<std::string> received_;
  std::vector<std::string> history_;
  std::size_t auto_idx_{0};
  int auto_ms_{0};
  std::chrono::steady_clock::time_point next_auto_;
  double cnt_[2]{0.0, 0.0};
  double rpm_[2]{0.0, 0.0};
  unsigned fault_{0};
};
