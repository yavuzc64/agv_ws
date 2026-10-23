#include "roboteq_driver/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <dirent.h>
#include <limits.h>
#include <stdlib.h>

#include <cerrno>
#include <fstream>
#include <cstring>
#include <stdexcept>

namespace roboteq_driver
{

namespace
{

[[noreturn]] void fail(const std::string & what)
{
  throw std::runtime_error(what + ": " + std::strerror(errno));
}

speed_t toSpeed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: throw std::runtime_error("unsupported baud rate " + std::to_string(baud));
  }
}

}  // namespace

SerialPort::~SerialPort() {close();}

void SerialPort::open(const std::string & path, int baud)
{
  close();
  const speed_t speed = toSpeed(baud);

  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    fail("open " + path);
  }

  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {
    const int e = errno;
    close();
    errno = e;
    fail("tcgetattr " + path);
  }
  cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    const int e = errno;
    close();
    errno = e;
    fail("tcsetattr " + path);
  }
  tcflush(fd_, TCIOFLUSH);

  // Best effort: refuse a second opener (e.g. a forgotten test script) and ask the UART
  // driver to hand received bytes up immediately instead of waiting for the FIFO timeout.
  ioctl(fd_, TIOCEXCL);
  serial_struct ss{};
  if (ioctl(fd_, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;
    ioctl(fd_, TIOCSSERIAL, &ss);
  }
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

std::size_t SerialPort::read(std::uint8_t * buf, std::size_t n, int timeout_ms)
{
  pollfd p{fd_, POLLIN, 0};
  const int r = ::poll(&p, 1, timeout_ms);
  if (r < 0) {
    if (errno == EINTR) {return 0;}
    fail("poll");
  }
  if (r == 0) {return 0;}
  if (p.revents & POLLIN) {
    const ssize_t k = ::read(fd_, buf, n);
    if (k > 0) {return static_cast<std::size_t>(k);}
    if (k < 0) {
      if (errno == EAGAIN || errno == EINTR) {return 0;}
      fail("read");
    }
    throw std::runtime_error("serial port closed (EOF)");
  }
  throw std::runtime_error("serial port error or hangup");
}

void SerialPort::write(const std::string & data)
{
  std::size_t off = 0;
  while (off < data.size()) {
    const ssize_t k = ::write(fd_, data.data() + off, data.size() - off);
    if (k >= 0) {
      off += static_cast<std::size_t>(k);
      continue;
    }
    if (errno == EINTR) {continue;}
    if (errno == EAGAIN) {
      pollfd p{fd_, POLLOUT, 0};
      if (::poll(&p, 1, 200) <= 0) {
        throw std::runtime_error("serial write timeout");
      }
      continue;
    }
    fail("write");
  }
}

void SerialPort::flushInput()
{
  if (fd_ >= 0) {tcflush(fd_, TCIFLUSH);}
}

std::vector<std::pair<int, std::string>> otherPortOpeners(const std::string & path)
{
  std::vector<std::pair<int, std::string>> out;
  char real[PATH_MAX];
  if (!::realpath(path.c_str(), real)) {return out;}
  const std::string target(real);

  DIR * proc = ::opendir("/proc");
  if (!proc) {return out;}
  while (const dirent * e = ::readdir(proc)) {
    const int pid = std::atoi(e->d_name);
    if (pid <= 0 || pid == ::getpid()) {continue;}
    const std::string fd_dir = "/proc/" + std::string(e->d_name) + "/fd";
    DIR * fds = ::opendir(fd_dir.c_str());
    if (!fds) {continue;}
    bool holds = false;
    while (const dirent * f = ::readdir(fds)) {
      char link[PATH_MAX];
      const ssize_t n = ::readlink((fd_dir + "/" + f->d_name).c_str(), link, sizeof link - 1);
      if (n > 0 && std::string(link, static_cast<std::size_t>(n)) == target) {
        holds = true;
        break;
      }
    }
    ::closedir(fds);
    if (holds) {
      std::ifstream cmd("/proc/" + std::string(e->d_name) + "/cmdline", std::ios::binary);
      std::string line((std::istreambuf_iterator<char>(cmd)), std::istreambuf_iterator<char>());
      for (char & c : line) {if (c == '\0') {c = ' ';}}
      out.emplace_back(pid, line);
    }
  }
  ::closedir(proc);
  return out;
}

}  // namespace roboteq_driver
