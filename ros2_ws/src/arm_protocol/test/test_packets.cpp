#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <string>

#include "arm_protocol/packets.hpp"

namespace arm_protocol {
namespace {

Command sample_command() {
  Command command;
  command.sequence = 0x01020304;
  command.torque = {1.5, -2.0, 3.25, -4.0, 5.0, -6.0, 7.0};
  command.gripper_width = 0.04;
  return command;
}

State sample_state() {
  State state;
  state.sequence = 7;
  state.last_command_sequence = std::numeric_limits<std::uint32_t>::max();
  state.mode = RobotMode::kStopped;
  state.robot_time_us = 0x0102030405060708;
  state.position = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  state.velocity = {-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7};
  state.torque = {10, 20, 30, 40, 50, 60, 70};
  state.gripper_width = 0.08;
  return state;
}

TEST(Crc32, MatchesPublishedCheckValue) {
  const std::string digits = "123456789";
  EXPECT_EQ(crc32(reinterpret_cast<const std::uint8_t*>(digits.data()), digits.size()), 0xCBF43926);
}

TEST(CommandPacket, SurvivesRoundTrip) {
  const Command sent = sample_command();
  const auto packet = encode(sent);
  Command received;
  ASSERT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kOk);
  EXPECT_EQ(received.sequence, sent.sequence);
  EXPECT_EQ(received.torque, sent.torque);
  EXPECT_EQ(received.gripper_width, sent.gripper_width);
}

TEST(StatePacket, SurvivesRoundTrip) {
  const State sent = sample_state();
  const auto packet = encode(sent);
  State received;
  ASSERT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kOk);
  EXPECT_EQ(received.sequence, sent.sequence);
  EXPECT_EQ(received.last_command_sequence, sent.last_command_sequence);
  EXPECT_EQ(received.mode, sent.mode);
  EXPECT_EQ(received.robot_time_us, sent.robot_time_us);
  EXPECT_EQ(received.position, sent.position);
  EXPECT_EQ(received.velocity, sent.velocity);
  EXPECT_EQ(received.torque, sent.torque);
  EXPECT_EQ(received.gripper_width, sent.gripper_width);
}

// Fixes the layout in docs/arm_interface.md, so that a change to it is noticed.
TEST(CommandPacket, HasDocumentedLayout) {
  const auto packet = encode(sample_command());
  const std::array<std::uint8_t, 20> expected = {
      'A',  'R',  'M',  '1',                    // magic
      1,    0,                                  // version
      1,    0,                                  // type
      0x04, 0x03, 0x02, 0x01,                   // sequence, little-endian
      0,    0,    0,    0,    0, 0, 0xF8, 0x3F  // 1.5 as a double
  };
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(packet[i], expected[i]) << "byte " << i;
  }
}

TEST(CommandPacket, RejectsDamageToAnyByte) {
  const auto good = encode(sample_command());
  for (std::size_t i = 0; i < good.size(); ++i) {
    auto damaged = good;
    damaged[i] ^= 0x10;
    Command received;
    EXPECT_NE(decode(damaged.data(), damaged.size(), received), DecodeResult::kOk) << "byte " << i;
    EXPECT_EQ(received.sequence, 0U) << "output changed for byte " << i;
  }
}

TEST(CommandPacket, RejectsWrongSizes) {
  const auto packet = encode(sample_command());
  Command received;
  EXPECT_EQ(decode(packet.data(), 0, received), DecodeResult::kWrongSize);
  EXPECT_EQ(decode(nullptr, 0, received), DecodeResult::kWrongSize);
  EXPECT_EQ(decode(packet.data(), packet.size() - 1, received), DecodeResult::kWrongSize);
}

TEST(CommandPacket, RejectsValuesThatAreNotFinite) {
  for (const double bad :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    Command command = sample_command();
    command.torque[3] = bad;
    const auto packet = encode(command);
    Command received;
    EXPECT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kInvalidValue);
  }
}

TEST(StatePacket, RejectsUnknownMode) {
  State state = sample_state();
  state.mode = static_cast<RobotMode>(9);
  const auto packet = encode(state);
  State received;
  EXPECT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kInvalidValue);
}

TEST(StatePacket, IsNotAcceptedAsCommand) {
  const auto packet = encode(sample_state());
  Command received;
  EXPECT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kWrongSize);
}

TEST(CommandPacket, ReportsWrongVersionAndType) {
  auto packet = encode(sample_command());
  packet[4] = 2;
  Command received;
  EXPECT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kWrongVersion);

  packet = encode(sample_command());
  packet[6] = 2;
  EXPECT_EQ(decode(packet.data(), packet.size(), received), DecodeResult::kWrongType);
}

}  // namespace
}  // namespace arm_protocol
