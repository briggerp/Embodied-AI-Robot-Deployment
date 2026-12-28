// The properties that differ between one arm and the next.
//
// SPOILER: if you are doing step 4 (simulation gap) or step 6 (fault diagnosis), do not
// read unit.cpp until you have written down your own answer.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "arm_protocol/packets.hpp"

namespace arm_sim {

struct Unit {
  arm_protocol::JointArray coulomb_friction{};  // N m
  arm_protocol::JointArray viscous_friction{};  // N m s/rad
  arm_protocol::JointArray encoder_offset{};    // rad, reading minus true position
  int torque_delay_cycles = 0;                  // cycles between a command and its effect
};

// The arm exactly as described in the supplier's data.
Unit data_sheet_unit();

// The arm with this serial number. The same number always gives the same arm.
Unit unit_from_serial(std::uint64_t serial);

enum class FaultKind {
  kLostPackets,
  kStalls,
  kEncoderSlip,
  kFrozenReading,
  kWeakMotor,
  kStiffJoint,
  kRepeatedPackets,
  kExtraLoad,
};

struct Fault {
  FaultKind kind = FaultKind::kLostPackets;
  std::size_t joint = 0;  // Counted from 0. Unused by faults that affect the whole arm.
  double start_s = 0.0;
  double size = 0.0;  // Meaning and unit depend on the kind.
};

inline constexpr int kFaultCases = 5;

// The fault behind case 1 to 5 of this arm. The five cases of one arm are all different.
std::optional<Fault> fault_from_case(std::uint64_t serial, int fault_case);

std::string describe(const Unit& unit);
std::string describe(const Fault& fault);

}  // namespace arm_sim
