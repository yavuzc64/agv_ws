#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace roboteq_driver
{

/// A query/config reply such as "C=1234:-5678" -> name "C", values {1234, -5678}.
struct Reply
{
  std::string name;
  std::vector<std::int64_t> values;
};

enum class LineKind { Empty, Ack, Nack, Reply, Junk };

struct ParsedLine
{
  LineKind kind{LineKind::Junk};
  Reply reply;
};

/// Parses one controller output line (without its terminating CR).
ParsedLine parseLine(std::string_view line);

/// Difference of two int32 hardware counters, safe across the +/-2^31 wrap.
inline std::int32_t counterDelta(std::int32_t current, std::int32_t previous)
{
  return static_cast<std::int32_t>(
    static_cast<std::uint32_t>(current) - static_cast<std::uint32_t>(previous));
}

/// Names of the set bits of ?FF (bit0 = lowest). Order follows the manual's table.
std::vector<std::string> decodeFaultFlags(std::uint32_t flags);

/// Names of the set bits of ?FM.
std::vector<std::string> decodeMotorFlags(std::uint32_t flags);

constexpr std::uint32_t kFaultEStop = 1u << 4;

}  // namespace roboteq_driver
