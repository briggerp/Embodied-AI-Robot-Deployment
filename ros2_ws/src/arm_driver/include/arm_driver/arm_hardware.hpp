#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "arm_driver/link_monitor.hpp"
#include "arm_driver/udp_connection.hpp"
#include "arm_protocol/packets.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_driver {

// Makes the arm available to ROS2. The controller manager of ros2_control loads this class as
// a plugin and calls its functions. Controllers never see it: they read and write named
// values, such as "joint1/position" and "joint1/effort".
class ArmHardware : public hardware_interface::SystemInterface {
 public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using Params = hardware_interface::HardwareComponentInterfaceParams;

  // Called once. Reads the settings from the URDF. Returns ERROR if they make no sense.
  CallbackReturn on_init(const Params& params) override;

  // Opens the connection and starts a new link monitor. Returns ERROR if the connection
  // cannot be opened. An exception must not leave this function.
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous) override;

  // Forgets old torques, so that the arm never starts with them.
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous) override;

  // Closes the connection.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous) override;

  // Called at the start of every cycle. Reads all the states that have arrived, and passes the
  // newest one on as position, velocity and effort of each joint. Returns ERROR once the link
  // is lost.
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;

  // Called at the end of every cycle while the hardware is active. Sends the torques that the
  // controllers have set. Sends nothing as long as a joint has no torque (NaN), so that the
  // brakes stay on until a controller is in charge.
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

 private:
  // Settings from the URDF.
  std::string robot_address_;
  std::uint16_t robot_port_ = 0;
  std::uint16_t local_port_ = 0;

  // Empty until on_configure() opens it.
  std::optional<UdpConnection> connection_;
  LinkMonitor monitor_;
  arm_protocol::Command command_;
};

}  // namespace arm_driver
