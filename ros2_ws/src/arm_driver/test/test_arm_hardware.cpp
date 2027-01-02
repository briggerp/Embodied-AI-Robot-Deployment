#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <thread>

#include "arm_driver/arm_hardware.hpp"
#include "fake_robot.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"

namespace arm_driver {
namespace {

using hardware_interface::return_type;
using CallbackReturn = ArmHardware::CallbackReturn;

std::uint16_t free_port() {
  const FakeRobot temporary;
  return temporary.port();
}

std::string joint_name(std::size_t index) { return "joint" + std::to_string(index + 1); }

class ArmHardwareTest : public testing::Test {
 protected:
  CallbackReturn init(const std::string& address = "127.0.0.1", std::size_t joints = 7) {
    hardware_interface::HardwareComponentParams params;
    auto& info = params.hardware_info;
    info.name = "arm";
    info.type = "system";
    info.is_async = false;
    info.hardware_plugin_name = "arm_driver/ArmHardware";
    info.hardware_parameters["robot_address"] = address;
    info.hardware_parameters["robot_port"] = std::to_string(robot.port());
    info.hardware_parameters["local_port"] = std::to_string(local_port);
    for (std::size_t i = 0; i < joints; ++i) {
      hardware_interface::ComponentInfo joint;
      joint.name = joint_name(i);
      joint.type = "joint";
      for (const char* name : {"position", "velocity", "effort"}) {
        hardware_interface::InterfaceInfo interface;
        interface.name = name;
        interface.data_type = "double";
        joint.state_interfaces.push_back(interface);
        if (interface.name == "effort") joint.command_interfaces.push_back(interface);
      }
      info.joints.push_back(joint);
    }
    params.clock = std::make_shared<rclcpp::Clock>();
    const CallbackReturn result = hardware.init(params);
    if (result == CallbackReturn::SUCCESS) {
      states = hardware.on_export_state_interfaces();
      commands = hardware.on_export_command_interfaces();
    }
    return result;
  }

  void start() {
    ASSERT_EQ(init(), CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  }

  void send_state(std::uint32_t sequence, double first_position) {
    arm_protocol::State state;
    state.sequence = sequence;
    for (std::size_t i = 0; i < arm_protocol::kJoints; ++i) {
      const double offset = static_cast<double>(i);
      state.position[i] = first_position + offset;
      state.velocity[i] = first_position + offset + 10.0;
      state.torque[i] = first_position + offset + 20.0;
    }
    const auto bytes = arm_protocol::encode(state);
    robot.send(bytes.data(), bytes.size(), local_port);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  return_type read() { return hardware.read(time, period); }
  return_type write() { return hardware.write(time, period); }

  void set_torques(double first) {
    for (std::size_t i = 0; i < arm_protocol::kJoints; ++i) {
      hardware.set_command(joint_name(i) + "/effort", first + static_cast<double>(i));
    }
  }

  const FakeRobot robot;
  const std::uint16_t local_port = free_port();
  ArmHardware hardware;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
  const rclcpp::Time time{0, 0, RCL_STEADY_TIME};
  const rclcpp::Duration period{0, 2000000};
};

// Step 1: settings and connection.

using ArmHardwareConnect = ArmHardwareTest;

TEST_F(ArmHardwareConnect, AcceptsSevenJointsOnly) {
  EXPECT_EQ(init("127.0.0.1", 6), CallbackReturn::ERROR);
}

TEST_F(ArmHardwareConnect, OpensAndClosesConnection) {
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_THROW(UdpConnection("127.0.0.1", 5600, local_port), std::exception);
  ASSERT_EQ(hardware.on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_NO_THROW(UdpConnection("127.0.0.1", 5600, local_port));
}

TEST_F(ArmHardwareConnect, ReportsConnectionThatCannotOpen) {
  ASSERT_EQ(init("not an address"), CallbackReturn::SUCCESS);
  CallbackReturn result = CallbackReturn::SUCCESS;
  EXPECT_NO_THROW(result = hardware.on_configure(rclcpp_lifecycle::State()));
  EXPECT_EQ(result, CallbackReturn::ERROR);
}

// Step 2: read.

using ArmHardwareRead = ArmHardwareTest;

TEST_F(ArmHardwareRead, PassesOnNewestState) {
  start();
  send_state(1, 0.1);
  send_state(2, 0.5);
  EXPECT_EQ(read(), return_type::OK);
  for (std::size_t i = 0; i < arm_protocol::kJoints; ++i) {
    const double offset = static_cast<double>(i);
    EXPECT_DOUBLE_EQ(hardware.get_state<double>(joint_name(i) + "/position"), 0.5 + offset);
    EXPECT_DOUBLE_EQ(hardware.get_state<double>(joint_name(i) + "/velocity"), 10.5 + offset);
    EXPECT_DOUBLE_EQ(hardware.get_state<double>(joint_name(i) + "/effort"), 20.5 + offset);
  }
}

TEST_F(ArmHardwareRead, IgnoresLateState) {
  start();
  send_state(2, 0.5);
  send_state(1, 0.1);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(hardware.get_state<double>("joint1/position"), 0.5);
}

TEST_F(ArmHardwareRead, WaitsForArmToStart) {
  start();
  for (int i = 0; i < 100; ++i) ASSERT_EQ(read(), return_type::OK);
}

TEST_F(ArmHardwareRead, ReportsLostLink) {
  start();
  send_state(1, 0.5);
  ASSERT_EQ(read(), return_type::OK);
  for (int i = 0; i < 19; ++i) ASSERT_EQ(read(), return_type::OK);
  EXPECT_EQ(read(), return_type::ERROR);
}

TEST_F(ArmHardwareRead, StartsAgainAfterLostLink) {
  start();
  send_state(100, 0.5);
  for (int i = 0; i < 30; ++i) read();
  ASSERT_EQ(read(), return_type::ERROR);
  ASSERT_EQ(hardware.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  send_state(1, 0.7);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(hardware.get_state<double>("joint1/position"), 0.7);
}

// Step 3: write.

using ArmHardwareWrite = ArmHardwareTest;

TEST_F(ArmHardwareWrite, SendsTorqueOfEveryJoint) {
  start();
  set_torques(1.5);
  EXPECT_EQ(write(), return_type::OK);
  const auto bytes = robot.receive();
  arm_protocol::Command command;
  ASSERT_EQ(arm_protocol::decode(bytes.data(), bytes.size(), command),
            arm_protocol::DecodeResult::kOk);
  for (std::size_t i = 0; i < arm_protocol::kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command.torque[i], 1.5 + static_cast<double>(i));
  }
}

TEST_F(ArmHardwareWrite, CountsUpTheSequenceNumber) {
  start();
  set_torques(0.0);
  arm_protocol::Command first;
  arm_protocol::Command second;
  ASSERT_EQ(write(), return_type::OK);
  auto bytes = robot.receive();
  ASSERT_EQ(arm_protocol::decode(bytes.data(), bytes.size(), first),
            arm_protocol::DecodeResult::kOk);
  ASSERT_EQ(write(), return_type::OK);
  bytes = robot.receive();
  ASSERT_EQ(arm_protocol::decode(bytes.data(), bytes.size(), second),
            arm_protocol::DecodeResult::kOk);
  EXPECT_EQ(second.sequence, first.sequence + 1U);
}

// The brakes stay on until every joint has a torque. The first packet that arrives here must
// therefore be the one that is sent after the last torque has been set.
TEST_F(ArmHardwareWrite, SendsNothingWithoutTorque) {
  start();
  EXPECT_EQ(write(), return_type::OK);
  set_torques(3.0);
  hardware.set_command("joint7/effort", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(write(), return_type::OK);
  set_torques(4.0);
  EXPECT_EQ(write(), return_type::OK);
  const auto bytes = robot.receive();
  arm_protocol::Command command;
  ASSERT_EQ(arm_protocol::decode(bytes.data(), bytes.size(), command),
            arm_protocol::DecodeResult::kOk);
  EXPECT_DOUBLE_EQ(command.torque[0], 4.0);
}

}  // namespace
}  // namespace arm_driver
