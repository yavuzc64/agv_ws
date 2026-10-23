#include <gtest/gtest.h>

#include <climits>

#include "roboteq_driver/protocol.hpp"

using namespace roboteq_driver;

TEST(Protocol, ParsesSingleAndMultiValueReplies)
{
  auto p = parseLine("C=1234:-5678");
  ASSERT_EQ(p.kind, LineKind::Reply);
  EXPECT_EQ(p.reply.name, "C");
  ASSERT_EQ(p.reply.values.size(), 2u);
  EXPECT_EQ(p.reply.values[0], 1234);
  EXPECT_EQ(p.reply.values[1], -5678);

  p = parseLine("V=135:246:4730");
  ASSERT_EQ(p.kind, LineKind::Reply);
  EXPECT_EQ(p.reply.values.size(), 3u);

  p = parseLine("MXRPM=2865");
  ASSERT_EQ(p.kind, LineKind::Reply);
  EXPECT_EQ(p.reply.name, "MXRPM");
  EXPECT_EQ(p.reply.values[0], 2865);
}

TEST(Protocol, ParsesFullInt32Range)
{
  auto p = parseLine("C=-2147483648:2147483647");
  ASSERT_EQ(p.kind, LineKind::Reply);
  EXPECT_EQ(p.reply.values[0], INT32_MIN);
  EXPECT_EQ(p.reply.values[1], INT32_MAX);
}

TEST(Protocol, AckNackAndWhitespace)
{
  EXPECT_EQ(parseLine("+").kind, LineKind::Ack);
  EXPECT_EQ(parseLine("-").kind, LineKind::Nack);
  EXPECT_EQ(parseLine("").kind, LineKind::Empty);
  EXPECT_EQ(parseLine("  \t").kind, LineKind::Empty);
  EXPECT_EQ(parseLine(" S=5:6 ").kind, LineKind::Reply);
}

TEST(Protocol, RejectsJunk)
{
  EXPECT_EQ(parseLine("?C").kind, LineKind::Junk);          // echoed command
  EXPECT_EQ(parseLine("C=").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("C=1::2").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("C=12a").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("=5").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("TOOLONGNAME=5").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("C=99999999999999999999").kind, LineKind::Junk);
  EXPECT_EQ(parseLine("C=-").kind, LineKind::Junk);
}

TEST(Protocol, CounterDeltaSurvivesWrap)
{
  EXPECT_EQ(counterDelta(10, 4), 6);
  EXPECT_EQ(counterDelta(-3, 5), -8);
  EXPECT_EQ(counterDelta(INT32_MIN + 5, INT32_MAX - 4), 10);   // forward across the wrap
  EXPECT_EQ(counterDelta(INT32_MAX - 4, INT32_MIN + 5), -10);  // backward across the wrap
}

TEST(Protocol, DecodesFlags)
{
  EXPECT_TRUE(decodeFaultFlags(0).empty());
  const auto f = decodeFaultFlags(kFaultEStop | 1u);
  ASSERT_EQ(f.size(), 2u);
  EXPECT_EQ(f[0], "OverHeat");
  EXPECT_EQ(f[1], "EStop");

  const auto m = decodeMotorFlags(0x08);
  ASSERT_EQ(m.size(), 1u);
  EXPECT_EQ(m[0], "QuickStop");
}
