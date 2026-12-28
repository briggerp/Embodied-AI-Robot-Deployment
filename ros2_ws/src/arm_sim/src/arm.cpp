#include "arm_sim/arm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace arm_sim {
namespace {

using arm_protocol::kJoints;
using arm_protocol::RobotMode;

constexpr double kGripperMax = 0.08;     // m
constexpr double kPositionNoise = 1e-4;  // rad
constexpr double kVelocityNoise = 5e-3;  // rad/s
constexpr double kTorqueNoise = 0.05;    // N m
constexpr std::size_t kRememberedPackets = 16;

ModelPtr load_model(const std::string& path) {
  char error[1000] = "";
  ModelPtr model(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
  if (!model) throw std::runtime_error("Cannot load " + path + ": " + error);
  return model;
}

// True when `a` comes after `b`, also when the counter has wrapped around.
bool is_newer(std::uint32_t a, std::uint32_t b) { return static_cast<std::int32_t>(a - b) > 0; }

bool is_parcel(const std::string& name) { return name.find("parcel") != std::string::npos; }
bool is_tray(const std::string& name) { return name.find("tray") != std::string::npos; }

double yaw_of(const mjtNum* quat) {
  return std::atan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]),
                    1 - 2 * (quat[2] * quat[2] + quat[3] * quat[3]));
}

}  // namespace

// The joints of the arm come first in the model, so joint i is entry i of qpos and qvel.
// The two fingers follow.
Arm::Arm(const std::string& model_path, const Unit& unit, std::optional<Fault> fault)
    : model_(load_model(model_path)),
      data_(mj_makeData(model_.get())),
      unit_(unit),
      fault_(std::move(fault)) {
  for (std::size_t i = 0; i < kJoints; ++i) {
    data_->qpos[i] = kHome[i];
    model_->dof_frictionloss[i] = unit_.coulomb_friction[i];
    model_->dof_damping[i] = unit_.viscous_friction[i];
  }
  data_->qpos[kJoints] = data_->qpos[kJoints + 1] = kGripperMax / 2;
  data_->ctrl[kJoints] = kGripperMax;
  delayed_torques_.assign(static_cast<std::size_t>(unit_.torque_delay_cycles), {});
  mj_forward(model_.get(), data_.get());
  read_sensors();
}

void Arm::shuffle_parcels(std::uint32_t seed) {
  std::mt19937 random(seed);
  // Computed by hand because standard distributions differ between libraries.
  const auto between = [&random](double low, double high) {
    return low + (high - low) * static_cast<double>(random()) / 4294967295.0;
  };
  std::vector<std::pair<double, double>> taken;
  for (int body = 0; body < model_->nbody; ++body) {
    if (!is_parcel(mj_id2name(model_.get(), mjOBJ_BODY, body))) continue;
    double x = 0, y = 0;
    bool free = false;
    while (!free) {
      x = between(0.35, 0.6);
      y = between(-0.3, 0.05);
      free = std::all_of(taken.begin(), taken.end(), [&](const auto& other) {
        return std::hypot(x - other.first, y - other.second) > 0.12;
      });
    }
    taken.emplace_back(x, y);
    const double yaw = between(-0.7, 0.7);
    mjtNum* pose = data_->qpos + model_->jnt_qposadr[model_->body_jntadr[body]];
    pose[0] = x;
    pose[1] = y;
    pose[3] = std::cos(yaw / 2);
    pose[4] = pose[5] = 0;
    pose[6] = std::sin(yaw / 2);
  }
  mj_forward(model_.get(), data_.get());
}

void Arm::cycle(const std::vector<Packet>& received) {
  if (fault_ && !fault_started_ && time() >= fault_->start_s) start_fault();

  const bool accepted = mode_ != RobotMode::kStopped && accept_newest(received);
  if (mode_ == RobotMode::kIdle && accepted) mode_ = RobotMode::kRunning;

  if (mode_ == RobotMode::kRunning) {
    if (accepted) {
      missed_in_a_row_ = 0;
      for (std::size_t i = 0; i < kJoints; ++i) {
        if (std::abs(command_->torque[i]) > kTorqueLimits[i]) {
          stop("the torque of joint " + std::to_string(i + 1) + " was above its limit");
          break;
        }
      }
    } else {
      ++missed_in_a_row_;
      ++total_missed_;
      if (missed_in_a_row_ >= kMaxMissedCommands) stop("20 commands in a row were missed");
    }
  }

  step_physics();
  ++cycles_;
  read_sensors();
}

bool Arm::accept_newest(const std::vector<Packet>& received) {
  bool accepted = false;
  for (const Packet& packet : received) {
    arm_protocol::Command command;
    if (decode(packet.data(), packet.size(), command) != arm_protocol::DecodeResult::kOk) continue;
    if (command_ && !is_newer(command.sequence, command_->sequence)) continue;
    command_ = command;
    accepted = true;
  }
  return accepted;
}

void Arm::stop(const std::string& reason) {
  mode_ = RobotMode::kStopped;
  stop_reason_ = reason;
}

void Arm::step_physics() {
  arm_protocol::JointArray torque{};
  if (mode_ == RobotMode::kRunning) {
    delayed_torques_.push_back(command_->torque);
    torque = delayed_torques_.front();
    delayed_torques_.pop_front();
    data_->ctrl[kJoints] = std::clamp(command_->gripper_width, 0.0, kGripperMax);
  }
  if (fault_active(FaultKind::kWeakMotor)) torque[fault_->joint] *= fault_->size;
  std::copy(torque.begin(), torque.end(), data_->ctrl);

  const bool brakes_on = mode_ != RobotMode::kRunning;
  const int steps = static_cast<int>(std::lround(kCycle / model_->opt.timestep));
  for (int step = 0; step < steps; ++step) {
    arm_protocol::JointArray held{};
    std::copy_n(data_->qpos, kJoints, held.begin());
    mj_step(model_.get(), data_.get());
    if (brakes_on) {
      std::copy(held.begin(), held.end(), data_->qpos);
      std::fill_n(data_->qvel, kJoints, 0.0);
    }
  }
}

void Arm::read_sensors() {
  std::normal_distribution<double> noise(0.0, 1.0);
  const arm_protocol::State previous = reading_;
  reading_.mode = mode_;
  reading_.last_command_sequence = command_ ? command_->sequence : 0;
  reading_.robot_time_us = cycles_ * 2000;
  reading_.gripper_width = data_->qpos[kJoints] + data_->qpos[kJoints + 1];
  for (std::size_t i = 0; i < kJoints; ++i) {
    reading_.position[i] =
        data_->qpos[i] + unit_.encoder_offset[i] + kPositionNoise * noise(random_);
    reading_.velocity[i] = data_->qvel[i] + kVelocityNoise * noise(random_);
    // The arm measures motor current, so it does not notice a weak motor.
    const double commanded = mode_ == RobotMode::kRunning && command_ ? command_->torque[i] : 0.0;
    reading_.torque[i] = commanded + kTorqueNoise * noise(random_);
  }

  if (fault_active(FaultKind::kEncoderSlip)) reading_.position[fault_->joint] += fault_->size;
  if (fault_active(FaultKind::kFrozenReading) && std::fmod(time(), 1.0) < fault_->size) {
    reading_.position[fault_->joint] = previous.position[fault_->joint];
    reading_.velocity[fault_->joint] = previous.velocity[fault_->joint];
  }
}

std::vector<Packet> Arm::state_packets() {
  reading_.sequence = ++sequence_;
  const auto bytes = encode(reading_);
  sent_.emplace_back(bytes.begin(), bytes.end());
  if (sent_.size() > kRememberedPackets) sent_.pop_front();

  const auto cycle_in_second = static_cast<double>(cycles_ % 500);
  if (fault_active(FaultKind::kLostPackets) && cycle_in_second < fault_->size) return {};
  if (fault_active(FaultKind::kStalls)) {
    held_back_.push_back(sent_.back());
    if (cycle_in_second < fault_->size) return {};
    return std::exchange(held_back_, {});
  }
  if (fault_active(FaultKind::kRepeatedPackets) && cycles_ % 5 == 0) {
    const auto lag = static_cast<std::size_t>(fault_->size);
    if (sent_.size() > lag) return {sent_.back(), sent_[sent_.size() - 1 - lag]};
  }
  return {sent_.back()};
}

bool Arm::fault_active(FaultKind kind) const { return fault_started_ && fault_->kind == kind; }

void Arm::start_fault() {
  fault_started_ = true;
  if (fault_->kind == FaultKind::kStiffJoint) {
    model_->dof_frictionloss[fault_->joint] += fault_->size;
  } else if (fault_->kind == FaultKind::kExtraLoad) {
    model_->body_mass[mj_name2id(model_.get(), mjOBJ_BODY, "hand")] += fault_->size;
  }
}

std::vector<SceneObject> Arm::scene() const {
  std::vector<SceneObject> objects;
  for (int body = 0; body < model_->nbody; ++body) {
    const std::string name = mj_id2name(model_.get(), mjOBJ_BODY, body);
    if (!is_parcel(name) && !is_tray(name)) continue;
    const mjtNum* position = data_->xpos + 3 * body;
    objects.push_back(
        {name, position[0], position[1], position[2], yaw_of(data_->xquat + 4 * body)});
  }
  return objects;
}

}  // namespace arm_sim
