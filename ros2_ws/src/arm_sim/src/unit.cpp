// SPOILER: see the note in unit.hpp before reading on.
#include "arm_sim/unit.hpp"

#include <array>
#include <cstdio>
#include <utility>

namespace arm_sim {
namespace {

constexpr double kDataSheetDamping = 1.0;

// SplitMix64. Standard library distributions may differ between compilers, and a serial
// number has to mean the same arm everywhere.
class Random {
 public:
  Random(std::uint64_t seed, std::uint64_t stream) : state_(seed * 0x9E3779B97F4A7C15 + stream) {}

  std::uint64_t next() {
    state_ += 0x9E3779B97F4A7C15;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EB;
    return z ^ (z >> 31);
  }

  double between(double low, double high) {
    return low + (high - low) * static_cast<double>(next() >> 11) * 0x1.0p-53;
  }

  std::size_t below(std::size_t count) { return static_cast<std::size_t>(next() % count); }

 private:
  std::uint64_t state_;
};

std::string line(const char* name, const arm_protocol::JointArray& values) {
  std::string text = name;
  for (const double value : values) {
    char number[32];
    std::snprintf(number, sizeof(number), " %8.4f", value);
    text += number;
  }
  return text + "\n";
}

}  // namespace

Unit data_sheet_unit() {
  Unit unit;
  unit.viscous_friction.fill(kDataSheetDamping);
  return unit;
}

Unit unit_from_serial(std::uint64_t serial) {
  Random random(serial, 1);
  Unit unit;
  for (std::size_t i = 0; i < arm_protocol::kJoints; ++i) {
    const bool large = i < 4;
    unit.coulomb_friction[i] = large ? random.between(0.6, 2.0) : random.between(0.2, 0.6);
    unit.viscous_friction[i] = kDataSheetDamping + random.between(0.2, 2.0);
    const double size = random.between(0.01, 0.04);
    unit.encoder_offset[i] = random.below(2) == 0 ? size : -size;
  }
  unit.torque_delay_cycles = 1 + static_cast<int>(random.below(4));
  return unit;
}

std::optional<Fault> fault_from_case(std::uint64_t serial, int fault_case) {
  if (fault_case < 1 || fault_case > kFaultCases) return std::nullopt;

  std::array<FaultKind, 8> kinds = {FaultKind::kLostPackets,     FaultKind::kStalls,
                                    FaultKind::kEncoderSlip,     FaultKind::kFrozenReading,
                                    FaultKind::kWeakMotor,       FaultKind::kStiffJoint,
                                    FaultKind::kRepeatedPackets, FaultKind::kExtraLoad};
  Random order(serial, 2);
  for (std::size_t i = kinds.size() - 1; i > 0; --i) std::swap(kinds[i], kinds[order.below(i + 1)]);

  Random random(serial, 100 + static_cast<std::uint64_t>(fault_case));
  Fault fault;
  fault.kind = kinds[static_cast<std::size_t>(fault_case - 1)];
  fault.start_s = random.between(4.0, 10.0);
  switch (fault.kind) {
    case FaultKind::kLostPackets:
      fault.size = static_cast<double>(6 + random.below(8));  // packets in a row
      break;
    case FaultKind::kStalls:
      fault.size = static_cast<double>(6 + random.below(8));  // cycles
      break;
    case FaultKind::kEncoderSlip:
      fault.joint = random.below(6);
      fault.size = random.between(0.06, 0.12) * (random.below(2) == 0 ? 1 : -1);  // rad
      break;
    case FaultKind::kFrozenReading:
      fault.joint = random.below(6);
      fault.size = random.between(0.1, 0.3);  // s per second
      break;
    case FaultKind::kWeakMotor:
      fault.joint = 1 + 2 * random.below(2);  // 2 or 4, which carry the arm's weight
      fault.size = random.between(0.6, 0.8);  // share of the commanded torque
      break;
    case FaultKind::kStiffJoint:
      fault.joint = random.below(4);
      fault.size = random.between(4.0, 8.0);  // N m of extra friction
      break;
    case FaultKind::kRepeatedPackets:
      fault.size = static_cast<double>(2 + random.below(4));  // cycles the old packet lags
      break;
    case FaultKind::kExtraLoad:
      fault.size = random.between(1.0, 2.0);  // kg
      break;
  }
  return fault;
}

std::string describe(const Unit& unit) {
  return line("Coulomb friction (N m)     ", unit.coulomb_friction) +
         line("Viscous friction (N m s/rad)", unit.viscous_friction) +
         line("Encoder offset (rad)       ", unit.encoder_offset) + "Torque delay (cycles)       " +
         std::to_string(unit.torque_delay_cycles) + "\n";
}

std::string describe(const Fault& fault) {
  const std::string joint = "joint " + std::to_string(fault.joint + 1);
  char size[32];
  std::snprintf(size, sizeof(size), "%.3g", fault.size);
  char start[32];
  std::snprintf(start, sizeof(start), "%.1f", fault.start_s);
  std::string text;
  switch (fault.kind) {
    case FaultKind::kLostPackets:
      text = std::string("Every second, ") + size + " packets in a row are lost";
      break;
    case FaultKind::kStalls:
      text = std::string("Every second, all packets are held back for ") + size + " cycles";
      break;
    case FaultKind::kEncoderSlip:
      text = "The reading of " + joint + " jumps by " + size + " rad";
      break;
    case FaultKind::kFrozenReading:
      text = "The reading of " + joint + " freezes for " + size + " s in every second";
      break;
    case FaultKind::kWeakMotor:
      text = "The motor of " + joint + " gives only " + size + " times the commanded torque";
      break;
    case FaultKind::kStiffJoint:
      text = "The friction of " + joint + " rises by " + size + " N m";
      break;
    case FaultKind::kRepeatedPackets:
      text = std::string("Old state packets, ") + size + " cycles late, are sent again";
      break;
    case FaultKind::kExtraLoad:
      text = std::string("The gripper carries ") + size + " kg more than expected";
      break;
  }
  return text + ", from " + start + " s on.\n";
}

}  // namespace arm_sim
