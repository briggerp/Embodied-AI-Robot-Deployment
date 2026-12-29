// The simulated arm: physics, brakes and the safety rules in docs/arm_interface.md.
// It has no clock and no network, so tests can step it directly.
#pragma once

#include <mujoco/mujoco.h>

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "arm_protocol/packets.hpp"
#include "arm_sim/link.hpp"
#include "arm_sim/unit.hpp"

namespace arm_sim {

inline constexpr double kCycle = 0.002;  // s
inline constexpr int kMaxMissedCommands = 20;
inline constexpr arm_protocol::JointArray kTorqueLimits = {87, 87, 87, 87, 12, 12, 12};
inline constexpr arm_protocol::JointArray kHome = {0, 0, 0, -1.57079, 0, 1.57079, -0.7853};

struct SceneObject {
  std::string name;
  double x, y, z;  // m
  double yaw;      // rad
};

struct ModelDeleter {
  void operator()(mjModel* model) const { mj_deleteModel(model); }
  void operator()(mjData* data) const { mj_deleteData(data); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, ModelDeleter>;

class Arm {
 public:
  Arm(const std::string& model_path, const Unit& unit, std::optional<Fault> fault = std::nullopt);

  // Puts the parcels at positions that depend only on the seed.
  void shuffle_parcels(std::uint32_t seed);

  // Runs one 2 ms cycle with the packets received since the last one.
  void cycle(const std::vector<Packet>& received);

  // The state packets to send after this cycle. Usually one.
  std::vector<Packet> state_packets();

  arm_protocol::State state() const { return reading_; }
  double time() const { return static_cast<double>(cycles_) * kCycle; }
  int missed_in_a_row() const { return missed_in_a_row_; }
  std::uint64_t total_missed() const { return total_missed_; }
  const std::string& stop_reason() const { return stop_reason_; }
  std::vector<SceneObject> scene() const;

  const mjModel* model() const { return model_.get(); }
  const mjData* data() const { return data_.get(); }

 private:
  bool accept_newest(const std::vector<Packet>& received);
  void stop(const std::string& reason);
  void step_physics();
  void read_sensors();
  bool fault_active(FaultKind kind) const;
  void start_fault();

  ModelPtr model_;
  DataPtr data_;
  Unit unit_;
  std::optional<Fault> fault_;
  bool fault_started_ = false;

  std::uint64_t cycles_ = 0;
  arm_protocol::RobotMode mode_ = arm_protocol::RobotMode::kIdle;
  std::optional<arm_protocol::Command> command_;
  std::deque<arm_protocol::JointArray> delayed_torques_;
  int missed_in_a_row_ = 0;
  std::uint64_t total_missed_ = 0;
  std::string stop_reason_;

  std::mt19937 random_{1};
  arm_protocol::State reading_;
  std::uint32_t sequence_ = 0;
  std::deque<Packet> sent_;  // Recent state packets, newest last.
  std::vector<Packet> held_back_;
};

}  // namespace arm_sim
