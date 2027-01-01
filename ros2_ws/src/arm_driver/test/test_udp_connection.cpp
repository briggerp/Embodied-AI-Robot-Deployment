#include <dirent.h>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <exception>
#include <optional>
#include <thread>
#include <vector>

#include "arm_driver/udp_connection.hpp"
#include "fake_robot.hpp"

namespace arm_driver {
namespace {

arm_protocol::State state_with(std::uint32_t sequence) {
  arm_protocol::State state;
  state.sequence = sequence;
  state.position[0] = 0.5;
  return state;
}

void send_state(const FakeRobot& robot, const UdpConnection& connection, std::uint32_t sequence) {
  const auto bytes = arm_protocol::encode(state_with(sequence));
  robot.send(bytes.data(), bytes.size(), connection.local_port());
}

// receive() returns immediately, so a test has to give the packet a moment to arrive.
std::optional<arm_protocol::State> wait_for_state(UdpConnection& connection) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < end) {
    if (auto state = connection.receive()) return state;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return std::nullopt;
}

int open_files() {
  DIR* directory = opendir("/proc/self/fd");
  int count = 0;
  while (readdir(directory) != nullptr) ++count;
  closedir(directory);
  return count;
}

// Step 1: open and close the socket.

TEST(UdpConnectionOpen, PicksFreePort) {
  const UdpConnection connection("127.0.0.1", 5600, 0);
  EXPECT_NE(connection.local_port(), 0);
}

TEST(UdpConnectionOpen, RejectsInvalidAddress) {
  EXPECT_THROW(UdpConnection("not an address", 5600, 0), std::exception);
}

TEST(UdpConnectionOpen, RejectsPortInUse) {
  const UdpConnection first("127.0.0.1", 5600, 0);
  EXPECT_THROW(UdpConnection("127.0.0.1", 5600, first.local_port()), std::exception);
}

TEST(UdpConnectionOpen, ClosesEverySocket) {
  const int before = open_files();
  {
    const UdpConnection connection("127.0.0.1", 5600, 0);
    EXPECT_EQ(open_files(), before + 1);
    EXPECT_THROW(UdpConnection("not an address", 5600, 0), std::exception);
    EXPECT_THROW(UdpConnection("127.0.0.1", 5600, connection.local_port()), std::exception);
    EXPECT_EQ(open_files(), before + 1);
  }
  EXPECT_EQ(open_files(), before);
}

// Step 2: receive states.

TEST(UdpConnectionReceive, DoesNotWait) {
  const FakeRobot robot;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(connection.receive().has_value());
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(100));
}

TEST(UdpConnectionReceive, ReturnsState) {
  const FakeRobot robot;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  send_state(robot, connection, 7);
  const auto state = wait_for_state(connection);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->sequence, 7U);
  EXPECT_DOUBLE_EQ(state->position[0], 0.5);
}

TEST(UdpConnectionReceive, ReturnsOldestFirst) {
  const FakeRobot robot;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  for (std::uint32_t sequence = 1; sequence <= 3; ++sequence) {
    send_state(robot, connection, sequence);
  }
  for (std::uint32_t sequence = 1; sequence <= 3; ++sequence) {
    const auto state = wait_for_state(connection);
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->sequence, sequence);
  }
  EXPECT_FALSE(connection.receive().has_value());
}

TEST(UdpConnectionReceive, CountsAndSkipsInvalidPackets) {
  const FakeRobot robot;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  const auto valid = arm_protocol::encode(state_with(1));

  auto damaged = valid;
  damaged[100] ^= 1U;
  robot.send(damaged.data(), damaged.size(), connection.local_port());

  robot.send(valid.data(), valid.size() - 1, connection.local_port());

  std::vector<std::uint8_t> too_long(valid.begin(), valid.end());
  too_long.push_back(0);
  robot.send(too_long.data(), too_long.size(), connection.local_port());

  robot.send(valid.data(), 0, connection.local_port());

  send_state(robot, connection, 2);
  const auto state = wait_for_state(connection);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->sequence, 2U);
  EXPECT_EQ(connection.invalid_packets(), 4U);
}

TEST(UdpConnectionReceive, IgnoresOtherSenders) {
  const FakeRobot robot;
  const FakeRobot stranger;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  send_state(stranger, connection, 1);
  send_state(robot, connection, 2);
  const auto state = wait_for_state(connection);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->sequence, 2U);
}

// Step 3: send commands.

TEST(UdpConnectionSend, SendsCommand) {
  const FakeRobot robot;
  UdpConnection connection("127.0.0.1", robot.port(), 0);
  arm_protocol::Command command;
  command.sequence = 42;
  command.torque[1] = -3.5;
  EXPECT_TRUE(connection.send(command));

  const auto bytes = robot.receive();
  arm_protocol::Command received;
  ASSERT_EQ(arm_protocol::decode(bytes.data(), bytes.size(), received),
            arm_protocol::DecodeResult::kOk);
  EXPECT_EQ(received.sequence, 42U);
  EXPECT_DOUBLE_EQ(received.torque[1], -3.5);
}

// The driver may start before the arm. Linux can report "connection refused" then, and that
// must not stop the driver.
TEST(UdpConnectionSend, SurvivesArmThatIsNotRunning) {
  std::uint16_t unused_port = 0;
  {
    const FakeRobot robot;
    unused_port = robot.port();
  }
  UdpConnection connection("127.0.0.1", unused_port, 0);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(connection.send(arm_protocol::Command{}));
    EXPECT_NO_THROW(EXPECT_FALSE(connection.receive().has_value()));
  }
}

}  // namespace
}  // namespace arm_driver
