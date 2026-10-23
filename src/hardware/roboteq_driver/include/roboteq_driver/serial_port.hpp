#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace roboteq_driver
{

/// Minimal raw 8N1 POSIX serial port. All failures throw std::runtime_error.
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  void open(const std::string & path, int baud);
  void close();
  bool isOpen() const {return fd_ >= 0;}

  /// Waits up to timeout_ms for data. Returns bytes read, 0 on timeout.
  /// Throws if the device disappeared or reports an error.
  std::size_t read(std::uint8_t * buf, std::size_t n, int timeout_ms);

  /// Writes the whole string or throws (200 ms stall limit).
  void write(const std::string & data);

  void flushInput();

private:
  int fd_{-1};
};

}  // namespace roboteq_driver
