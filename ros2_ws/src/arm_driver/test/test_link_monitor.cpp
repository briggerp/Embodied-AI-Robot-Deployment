#include <gtest/gtest.h>

#include <limits>

#include "arm_driver/link_monitor.hpp"

namespace arm_driver {
namespace {

void end_cycles(LinkMonitor& monitor, int count) {
  for (int i = 0; i < count; ++i) monitor.end_cycle();
}

TEST(LinkMonitor, AcceptsPacketsInOrder) {
  LinkMonitor monitor;
  EXPECT_TRUE(monitor.on_packet(7));
  EXPECT_TRUE(monitor.on_packet(8));
  EXPECT_TRUE(monitor.on_packet(9));
  EXPECT_EQ(monitor.counts().accepted, 3U);
  EXPECT_EQ(monitor.counts().skipped, 0U);
  EXPECT_EQ(monitor.counts().discarded, 0U);
}

TEST(LinkMonitor, CountsSkippedPackets) {
  LinkMonitor monitor;
  monitor.on_packet(1);
  EXPECT_TRUE(monitor.on_packet(5));
  EXPECT_EQ(monitor.counts().skipped, 3U);
}

TEST(LinkMonitor, DiscardsLateAndRepeatedPackets) {
  LinkMonitor monitor;
  monitor.on_packet(1);
  monitor.on_packet(3);
  EXPECT_FALSE(monitor.on_packet(2));
  EXPECT_FALSE(monitor.on_packet(3));
  EXPECT_EQ(monitor.counts().accepted, 2U);
  EXPECT_EQ(monitor.counts().discarded, 2U);
  EXPECT_TRUE(monitor.on_packet(4));
  EXPECT_EQ(monitor.counts().skipped, 1U);
}

TEST(LinkMonitor, AcceptsAnyFirstPacket) {
  for (const std::uint32_t first : {0U, 5U, 0x80000000U, 0xFFFFFFFFU}) {
    LinkMonitor monitor;
    EXPECT_TRUE(monitor.on_packet(first)) << first;
    EXPECT_EQ(monitor.counts().skipped, 0U) << first;
  }
}

// At 500 Hz the counter returns to 0 after 99 days, and the arm must not stop then.
TEST(LinkMonitor, SurvivesCounterReturningToZero) {
  LinkMonitor monitor;
  monitor.on_packet(std::numeric_limits<std::uint32_t>::max() - 1);
  EXPECT_TRUE(monitor.on_packet(1));
  EXPECT_EQ(monitor.counts().skipped, 2U);
  EXPECT_FALSE(monitor.on_packet(std::numeric_limits<std::uint32_t>::max()));
}

TEST(LinkMonitor, LosesLinkAtLimitAndNotBefore) {
  LinkMonitor monitor(20);
  monitor.on_packet(1);
  monitor.end_cycle();  // This cycle had a packet.
  end_cycles(monitor, 19);
  EXPECT_FALSE(monitor.link_lost());
  monitor.end_cycle();
  EXPECT_TRUE(monitor.link_lost());
}

TEST(LinkMonitor, NewPacketRestartsTheCount) {
  LinkMonitor monitor(20);
  monitor.on_packet(1);
  end_cycles(monitor, 20);
  EXPECT_FALSE(monitor.link_lost());
  monitor.on_packet(2);
  end_cycles(monitor, 20);
  EXPECT_FALSE(monitor.link_lost());
  monitor.end_cycle();
  EXPECT_TRUE(monitor.link_lost());
}

TEST(LinkMonitor, OldPacketsDoNotKeepLinkAlive) {
  LinkMonitor monitor(20);
  monitor.on_packet(5);
  monitor.end_cycle();
  for (int i = 0; i < 20; ++i) {
    monitor.on_packet(5);
    monitor.end_cycle();
  }
  EXPECT_TRUE(monitor.link_lost());
}

TEST(LinkMonitor, StaysLostWhenPacketsReturn) {
  LinkMonitor monitor(3);
  monitor.on_packet(1);
  end_cycles(monitor, 4);
  ASSERT_TRUE(monitor.link_lost());
  monitor.on_packet(2);
  monitor.end_cycle();
  EXPECT_TRUE(monitor.link_lost());
}

TEST(LinkMonitor, RejectsOldPacketsAfterLinkIsLost) {
  LinkMonitor monitor(3);
  monitor.on_packet(5);
  end_cycles(monitor, 4);
  ASSERT_TRUE(monitor.link_lost());
  EXPECT_FALSE(monitor.on_packet(5));
  EXPECT_FALSE(monitor.on_packet(4));
  EXPECT_EQ(monitor.counts().discarded, 2U);
}

TEST(LinkMonitor, WaitsForFirstPacket) {
  LinkMonitor monitor(3);
  end_cycles(monitor, 100);
  EXPECT_FALSE(monitor.link_lost());
}

TEST(LinkMonitor, ResetStartsAgain) {
  LinkMonitor monitor(3);
  monitor.on_packet(100);
  end_cycles(monitor, 10);
  monitor.reset();
  EXPECT_FALSE(monitor.link_lost());
  EXPECT_EQ(monitor.counts().accepted, 0U);
  end_cycles(monitor, 10);
  EXPECT_FALSE(monitor.link_lost());
  EXPECT_TRUE(monitor.on_packet(1));
}

}  // namespace
}  // namespace arm_driver
