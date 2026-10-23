#include "roboteq_driver/protocol.hpp"

#include <cctype>

namespace roboteq_driver
{

namespace
{

bool parseInt(std::string_view s, std::int64_t & out)
{
  if (s.empty()) {return false;}
  bool neg = false;
  std::size_t i = 0;
  if (s[0] == '-' || s[0] == '+') {
    neg = (s[0] == '-');
    i = 1;
  }
  if (i >= s.size() || s.size() - i > 18) {return false;}
  std::int64_t v = 0;
  for (; i < s.size(); ++i) {
    if (s[i] < '0' || s[i] > '9') {return false;}
    v = v * 10 + (s[i] - '0');
  }
  out = neg ? -v : v;
  return true;
}

}  // namespace

ParsedLine parseLine(std::string_view s)
{
  ParsedLine out;
  while (!s.empty() && static_cast<unsigned char>(s.front()) <= 0x20) {s.remove_prefix(1);}
  while (!s.empty() && static_cast<unsigned char>(s.back()) <= 0x20) {s.remove_suffix(1);}

  if (s.empty()) {
    out.kind = LineKind::Empty;
    return out;
  }
  if (s == "+") {
    out.kind = LineKind::Ack;
    return out;
  }
  if (s == "-") {
    out.kind = LineKind::Nack;
    return out;
  }

  const std::size_t eq = s.find('=');
  if (eq == std::string_view::npos || eq == 0 || eq > 8) {return out;}
  for (std::size_t i = 0; i < eq; ++i) {
    if (!std::isalnum(static_cast<unsigned char>(s[i]))) {return out;}
  }

  std::vector<std::int64_t> values;
  std::string_view rest = s.substr(eq + 1);
  while (true) {
    const std::size_t colon = rest.find(':');
    std::int64_t v = 0;
    if (!parseInt(rest.substr(0, colon), v)) {return out;}
    values.push_back(v);
    if (colon == std::string_view::npos) {break;}
    rest.remove_prefix(colon + 1);
  }

  out.kind = LineKind::Reply;
  out.reply.name = std::string(s.substr(0, eq));
  out.reply.values = std::move(values);
  return out;
}

namespace
{

std::vector<std::string> decode(std::uint32_t flags, const char * const * names, int n)
{
  std::vector<std::string> out;
  for (int i = 0; i < n; ++i) {
    if (flags & (1u << i)) {out.emplace_back(names[i]);}
  }
  return out;
}

}  // namespace

std::vector<std::string> decodeFaultFlags(std::uint32_t flags)
{
  static const char * const kNames[] = {
    "OverHeat", "OverVoltage", "UnderVoltage", "Short", "EStop", "MotorSensorFault",
    "MosFail", "DefaultConfigLoaded"};
  return decode(flags, kNames, 8);
}

std::vector<std::string> decodeMotorFlags(std::uint32_t flags)
{
  static const char * const kNames[] = {
    "AmpLimit", "Stall", "LoopError", "QuickStop", "FwdLimit", "RevLimit", "AmpTrigger"};
  return decode(flags, kNames, 7);
}

}  // namespace roboteq_driver
