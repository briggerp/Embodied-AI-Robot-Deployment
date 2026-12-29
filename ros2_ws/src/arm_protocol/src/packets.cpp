#include "arm_protocol/packets.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace arm_protocol {
namespace {

static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == 8);

constexpr std::uint32_t kMagic = 0x314D5241;  // "ARM1" in the byte stream
constexpr std::uint16_t kCommandType = 1;
constexpr std::uint16_t kStateType = 2;
constexpr std::size_t kChecksumSize = 4;

// Writes little-endian values, whatever the byte order of the machine.
class Writer {
 public:
  explicit Writer(std::uint8_t* data) : data_(data) {}

  template <typename Unsigned>
  void integer(Unsigned value) {
    for (std::size_t i = 0; i < sizeof(Unsigned); ++i) {
      data_[offset_++] = static_cast<std::uint8_t>((value >> (8 * i)) & 0xFF);
    }
  }

  void real(double value) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    integer(bits);
  }

  void joints(const JointArray& values) {
    for (const double value : values) real(value);
  }

  std::size_t offset() const { return offset_; }

 private:
  std::uint8_t* data_;
  std::size_t offset_ = 0;
};

class Reader {
 public:
  explicit Reader(const std::uint8_t* data) : data_(data) {}

  template <typename Unsigned>
  Unsigned integer() {
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < sizeof(Unsigned); ++i) {
      value |= static_cast<std::uint64_t>(data_[offset_++]) << (8 * i);
    }
    return static_cast<Unsigned>(value);
  }

  double real() {
    const auto bits = integer<std::uint64_t>();
    double value = 0.0;
    std::memcpy(&value, &bits, sizeof(value));
    finite_ = finite_ && std::isfinite(value);
    return value;
  }

  JointArray joints() {
    JointArray values{};
    for (double& value : values) value = real();
    return values;
  }

  bool all_finite() const { return finite_; }

 private:
  const std::uint8_t* data_;
  std::size_t offset_ = 0;
  bool finite_ = true;
};

void write_header(Writer& writer, std::uint16_t type, std::uint32_t sequence) {
  writer.integer(kMagic);
  writer.integer(kVersion);
  writer.integer(type);
  writer.integer(sequence);
}

void write_checksum(Writer& writer, const std::uint8_t* data) {
  writer.integer(crc32(data, writer.offset()));
}

// Checks everything up to the sequence number, which is left for the caller.
DecodeResult check_packet(Reader& reader, const std::uint8_t* data, std::size_t size,
                          std::size_t expected_size, std::uint16_t expected_type) {
  if (data == nullptr || size != expected_size) return DecodeResult::kWrongSize;
  if (reader.integer<std::uint32_t>() != kMagic) return DecodeResult::kWrongMagic;
  if (reader.integer<std::uint16_t>() != kVersion) return DecodeResult::kWrongVersion;
  if (reader.integer<std::uint16_t>() != expected_type) return DecodeResult::kWrongType;

  Reader checksum(data + size - kChecksumSize);
  if (checksum.integer<std::uint32_t>() != crc32(data, size - kChecksumSize)) {
    return DecodeResult::kWrongChecksum;
  }
  return DecodeResult::kOk;
}

}  // namespace

std::array<std::uint8_t, kCommandSize> encode(const Command& command) {
  std::array<std::uint8_t, kCommandSize> packet{};
  Writer writer(packet.data());
  write_header(writer, kCommandType, command.sequence);
  writer.joints(command.torque);
  writer.real(command.gripper_width);
  write_checksum(writer, packet.data());
  return packet;
}

std::array<std::uint8_t, kStateSize> encode(const State& state) {
  std::array<std::uint8_t, kStateSize> packet{};
  Writer writer(packet.data());
  write_header(writer, kStateType, state.sequence);
  writer.integer(state.last_command_sequence);
  writer.integer(static_cast<std::uint32_t>(state.mode));
  writer.integer(state.robot_time_us);
  writer.joints(state.position);
  writer.joints(state.velocity);
  writer.joints(state.torque);
  writer.real(state.gripper_width);
  write_checksum(writer, packet.data());
  return packet;
}

DecodeResult decode(const std::uint8_t* data, std::size_t size, Command& out) {
  Reader reader(data);
  const DecodeResult result = check_packet(reader, data, size, kCommandSize, kCommandType);
  if (result != DecodeResult::kOk) return result;

  Command command;
  command.sequence = reader.integer<std::uint32_t>();
  command.torque = reader.joints();
  command.gripper_width = reader.real();
  if (!reader.all_finite()) return DecodeResult::kInvalidValue;

  out = command;
  return DecodeResult::kOk;
}

DecodeResult decode(const std::uint8_t* data, std::size_t size, State& out) {
  Reader reader(data);
  const DecodeResult result = check_packet(reader, data, size, kStateSize, kStateType);
  if (result != DecodeResult::kOk) return result;

  State state;
  state.sequence = reader.integer<std::uint32_t>();
  state.last_command_sequence = reader.integer<std::uint32_t>();
  const auto mode = reader.integer<std::uint32_t>();
  state.robot_time_us = reader.integer<std::uint64_t>();
  state.position = reader.joints();
  state.velocity = reader.joints();
  state.torque = reader.joints();
  state.gripper_width = reader.real();
  if (!reader.all_finite() || mode > static_cast<std::uint32_t>(RobotMode::kStopped)) {
    return DecodeResult::kInvalidValue;
  }
  state.mode = static_cast<RobotMode>(mode);

  out = state;
  return DecodeResult::kOk;
}

const char* to_string(DecodeResult result) {
  switch (result) {
    case DecodeResult::kOk:
      return "ok";
    case DecodeResult::kWrongSize:
      return "wrong size";
    case DecodeResult::kWrongMagic:
      return "not an arm packet";
    case DecodeResult::kWrongVersion:
      return "unsupported protocol version";
    case DecodeResult::kWrongType:
      return "unexpected packet type";
    case DecodeResult::kWrongChecksum:
      return "wrong checksum";
    case DecodeResult::kInvalidValue:
      return "invalid value";
  }
  return "unknown";
}

std::uint32_t crc32(const std::uint8_t* data, std::size_t size) {
  std::uint32_t crc = 0xFFFFFFFF;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) != 0 ? 0xEDB88320 : 0);
    }
  }
  return ~crc;
}

}  // namespace arm_protocol
