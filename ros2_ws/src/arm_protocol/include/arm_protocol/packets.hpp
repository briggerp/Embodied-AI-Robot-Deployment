// Packets exchanged with the arm over UDP. The byte layout is specified in
// docs/arm_interface.md.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace arm_protocol {

inline constexpr std::size_t kJoints = 7;
inline constexpr std::uint16_t kVersion = 1;

inline constexpr std::size_t kCommandSize = 80;
inline constexpr std::size_t kStateSize = 208;

using JointArray = std::array<double, kJoints>;

enum class RobotMode : std::uint32_t {
  kIdle = 0,     // Brakes on, waiting for the first valid command.
  kRunning = 1,  // Applying the commanded torques.
  kStopped = 2,  // Safety stop, brakes on until the arm is reset.
};

struct Command {
  std::uint32_t sequence = 0;
  JointArray torque{};         // N m
  double gripper_width = 0.0;  // m, distance between the fingers
};

struct State {
  std::uint32_t sequence = 0;
  std::uint32_t last_command_sequence = 0;
  RobotMode mode = RobotMode::kIdle;
  std::uint64_t robot_time_us = 0;  // Robot clock, not synchronised with the PC.
  JointArray position{};            // rad
  JointArray velocity{};            // rad/s
  JointArray torque{};              // N m
  double gripper_width = 0.0;       // m
};

enum class DecodeResult {
  kOk,
  kWrongSize,
  kWrongMagic,
  kWrongVersion,
  kWrongType,
  kWrongChecksum,
  kInvalidValue,  // NaN, infinity or an unknown mode.
};

std::array<std::uint8_t, kCommandSize> encode(const Command& command);
std::array<std::uint8_t, kStateSize> encode(const State& state);

// `out` is written only when the result is kOk.
DecodeResult decode(const std::uint8_t* data, std::size_t size, Command& out);
DecodeResult decode(const std::uint8_t* data, std::size_t size, State& out);

const char* to_string(DecodeResult result);

// CRC-32 as used by Ethernet and zip (reflected polynomial 0xEDB88320).
std::uint32_t crc32(const std::uint8_t* data, std::size_t size);

}  // namespace arm_protocol
