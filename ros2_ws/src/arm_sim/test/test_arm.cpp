#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <set>

#include "arm_sim/arm.hpp"

namespace arm_sim {
namespace {

using arm_protocol::Command;
using arm_protocol::JointArray;
using arm_protocol::kJoints;
using arm_protocol::RobotMode;
using arm_protocol::State;

Packet pack(const Command& command) {
  const auto bytes = encode(command);
  return {bytes.begin(), bytes.end()};
}

// Drives the arm from inside the simulator, with the exact torques that hold it still.
class Holder {
 public:
  explicit Holder(Arm& arm) : arm_(arm) {}

  Command command() {
    Command command;
    command.sequence = ++sequence_;
    std::copy_n(arm_.data()->qfrc_bias, kJoints, command.torque.begin());
    command.gripper_width = 0.08;
    return command;
  }

  void hold(int cycles) {
    for (int i = 0; i < cycles; ++i) arm_.cycle({pack(command())});
  }

 private:
  Arm& arm_;
  std::uint32_t sequence_ = 0;
};

double furthest_from(const Arm& arm, const JointArray& position) {
  double furthest = 0;
  for (std::size_t i = 0; i < kJoints; ++i) {
    furthest = std::max(furthest, std::abs(arm.data()->qpos[i] - position[i]));
  }
  return furthest;
}

class ArmTest : public ::testing::Test {
 protected:
  Arm arm{SCENE_PATH, data_sheet_unit()};
  Holder holder{arm};
};

TEST_F(ArmTest, BrakesHoldUntilFirstCommand) {
  for (int i = 0; i < 500; ++i) arm.cycle({});
  EXPECT_EQ(arm.state().mode, RobotMode::kIdle);
  EXPECT_LT(furthest_from(arm, kHome), 1e-9);
}

TEST_F(ArmTest, StaysStillUnderGravityCompensation) {
  holder.hold(500);
  EXPECT_EQ(arm.state().mode, RobotMode::kRunning);
  EXPECT_LT(furthest_from(arm, kHome), 1e-3);
}

TEST_F(ArmTest, FallsWithoutTorque) {
  Command command;
  for (std::uint32_t i = 1; i <= 100; ++i) {
    command.sequence = i;
    arm.cycle({pack(command)});
  }
  EXPECT_GT(furthest_from(arm, kHome), 0.05);
}

TEST_F(ArmTest, StopsAfterTwentyMissedCommandsAndNotBefore) {
  holder.hold(10);
  for (int i = 0; i < 19; ++i) arm.cycle({});
  EXPECT_EQ(arm.state().mode, RobotMode::kRunning);
  holder.hold(1);
  for (int i = 0; i < 19; ++i) arm.cycle({});
  EXPECT_EQ(arm.state().mode, RobotMode::kRunning);
  arm.cycle({});
  EXPECT_EQ(arm.state().mode, RobotMode::kStopped);
  EXPECT_NE(arm.stop_reason().find("missed"), std::string::npos);
}

TEST_F(ArmTest, StaysStoppedWhenCommandsReturn) {
  holder.hold(10);
  for (int i = 0; i < kMaxMissedCommands; ++i) arm.cycle({});
  JointArray stopped_at{};
  std::copy_n(arm.data()->qpos, kJoints, stopped_at.begin());
  holder.hold(500);
  EXPECT_EQ(arm.state().mode, RobotMode::kStopped);
  EXPECT_LT(furthest_from(arm, stopped_at), 1e-9);
}

TEST_F(ArmTest, StopsWhenTorqueIsAboveLimit) {
  holder.hold(10);
  Command command = holder.command();
  command.torque[5] = -12.5;
  arm.cycle({pack(command)});
  EXPECT_EQ(arm.state().mode, RobotMode::kStopped);
  EXPECT_NE(arm.stop_reason().find("joint 6"), std::string::npos);
}

TEST_F(ArmTest, IgnoresOldAndDamagedCommands) {
  holder.hold(10);
  Command old = holder.command();
  old.sequence = 10;
  arm.cycle({pack(old)});
  EXPECT_EQ(arm.missed_in_a_row(), 1);

  Packet damaged = pack(holder.command());
  damaged[20] ^= 1;
  arm.cycle({damaged});
  EXPECT_EQ(arm.missed_in_a_row(), 2);
}

TEST_F(ArmTest, UsesNewestOfSeveralCommands) {
  Command first = holder.command();
  Command second = holder.command();
  arm.cycle({pack(second), pack(first)});
  EXPECT_EQ(arm.state().last_command_sequence, second.sequence);
}

TEST_F(ArmTest, AcceptsSequenceNumberThatWrapsAround) {
  Command command = holder.command();
  command.sequence = 0xFFFFFFFF;
  arm.cycle({pack(command)});
  command.sequence = 0;
  arm.cycle({pack(command)});
  EXPECT_EQ(arm.missed_in_a_row(), 0);
}

TEST_F(ArmTest, GripperClosesOnCommand) {
  for (int i = 0; i < 500; ++i) {
    Command command = holder.command();
    command.gripper_width = 0.02;
    arm.cycle({pack(command)});
  }
  EXPECT_NEAR(arm.state().gripper_width, 0.02, 0.002);
}

TEST_F(ArmTest, NumbersStatePacketsAndStampsTime) {
  for (std::uint32_t i = 1; i <= 3; ++i) {
    arm.cycle({});
    const auto packets = arm.state_packets();
    ASSERT_EQ(packets.size(), 1U);
    State state;
    ASSERT_EQ(decode(packets[0].data(), packets[0].size(), state), arm_protocol::DecodeResult::kOk);
    EXPECT_EQ(state.sequence, i);
    EXPECT_EQ(state.robot_time_us, 2000U * i);
  }
}

TEST_F(ArmTest, ShufflesParcelsRepeatably) {
  Arm other{SCENE_PATH, data_sheet_unit()};
  arm.shuffle_parcels(5);
  other.shuffle_parcels(5);
  const auto first = arm.scene();
  const auto second = other.scene();
  ASSERT_EQ(first.size(), 6U);
  for (std::size_t i = 0; i < first.size(); ++i) {
    EXPECT_EQ(first[i].x, second[i].x);
    EXPECT_EQ(first[i].y, second[i].y);
  }
  other.shuffle_parcels(6);
  EXPECT_NE(first.back().x, other.scene().back().x);
}

TEST(Unit, SameSerialGivesSameArm) {
  EXPECT_EQ(describe(unit_from_serial(12)), describe(unit_from_serial(12)));
  EXPECT_NE(describe(unit_from_serial(12)), describe(unit_from_serial(13)));
}

TEST(Unit, FrictionHoldsJointAgainstSmallTorque) {
  Unit unit = data_sheet_unit();
  Arm smooth{SCENE_PATH, unit};
  unit.coulomb_friction[0] = 1.0;
  Arm rough{SCENE_PATH, unit};
  for (Arm* arm : {&smooth, &rough}) {
    Holder holder(*arm);
    for (int i = 0; i < 500; ++i) {
      Command command = holder.command();
      command.torque[0] += 0.7;
      arm->cycle({pack(command)});
    }
  }
  EXPECT_GT(smooth.data()->qpos[0], 0.05);
  EXPECT_LT(std::abs(rough.data()->qpos[0]), 0.005);
}

TEST(Unit, EncoderOffsetShowsInReadingOnly) {
  Unit unit = data_sheet_unit();
  unit.encoder_offset[2] = 0.03;
  Arm arm{SCENE_PATH, unit};
  EXPECT_NEAR(arm.data()->qpos[2], 0.0, 1e-9);
  EXPECT_NEAR(arm.state().position[2], 0.03, 1e-3);
}

TEST(Unit, TorqueArrivesAfterDelay) {
  Unit unit = data_sheet_unit();
  unit.torque_delay_cycles = 3;
  Arm arm{SCENE_PATH, unit};
  Command command;
  command.torque[0] = 20;
  for (std::uint32_t i = 1; i <= 4; ++i) {
    command.sequence = i;
    arm.cycle({pack(command)});
    if (i <= 3) {
      EXPECT_EQ(arm.data()->ctrl[0], 0) << i;
    }
  }
  EXPECT_EQ(arm.data()->ctrl[0], 20);
}

TEST(Fault, CasesOfOneArmAreDifferent) {
  for (std::uint64_t serial = 1; serial <= 50; ++serial) {
    std::set<FaultKind> kinds;
    for (int i = 1; i <= kFaultCases; ++i) kinds.insert(fault_from_case(serial, i)->kind);
    EXPECT_EQ(kinds.size(), 5U);
  }
  EXPECT_FALSE(fault_from_case(1, 0));
  EXPECT_FALSE(fault_from_case(1, 6));
}

// Every fault has to leave a trace in what the computer receives, or nobody could find it.
TEST(Fault, EachKindIsVisibleFromOutside) {
  const Fault faults[] = {
      {FaultKind::kLostPackets, 0, 0.5, 8},     {FaultKind::kStalls, 0, 0.5, 8},
      {FaultKind::kEncoderSlip, 1, 0.5, 0.08},  {FaultKind::kFrozenReading, 1, 0.5, 0.2},
      {FaultKind::kWeakMotor, 1, 0.5, 0.7},     {FaultKind::kStiffJoint, 0, 0.5, 6},
      {FaultKind::kRepeatedPackets, 0, 0.5, 3}, {FaultKind::kExtraLoad, 0, 0.5, 1.5},
  };
  for (const Fault& fault : faults) {
    Arm healthy{SCENE_PATH, data_sheet_unit()};
    Arm faulty{SCENE_PATH, data_sheet_unit(), fault};
    Holder driver(healthy);
    double difference = 0;
    bool packets_differ = false;
    for (int i = 0; i < 1000; ++i) {
      Command command = driver.command();
      command.torque[0] += 3 * std::sin(0.01 * i);  // Keep joint 1 moving.
      healthy.cycle({pack(command)});
      faulty.cycle({pack(command)});
      packets_differ |= healthy.state_packets().size() != faulty.state_packets().size();
      for (std::size_t j = 0; j < kJoints; ++j) {
        difference = std::max(difference,
                              std::abs(healthy.state().position[j] - faulty.state().position[j]));
        difference = std::max(
            difference, 0.1 * std::abs(healthy.state().velocity[j] - faulty.state().velocity[j]));
      }
    }
    EXPECT_TRUE(packets_differ || difference > 0.005) << describe(fault) << difference;
  }
}

// The controller will compute gravity from the URDF, so it has to describe the same arm.
TEST(Description, GivesSameGravityAndInertiaAsSimulatedArm) {
  char error[1000] = "";
  const ModelPtr urdf(mj_loadXML(URDF_PATH, nullptr, error, sizeof(error)));
  ASSERT_TRUE(urdf) << error;
  const ModelPtr model(mj_loadXML(ARM_PATH, nullptr, error, sizeof(error)));
  ASSERT_TRUE(model) << error;
  ASSERT_EQ(urdf->nv, model->nv);
  mju_zero(model->dof_armature, model->nv);  // URDF cannot express motor inertia.

  const DataPtr a(mj_makeData(urdf.get()));
  const DataPtr b(mj_makeData(model.get()));
  std::mt19937 random(3);
  std::uniform_real_distribution<double> share(0, 1);
  for (int pose = 0; pose < 50; ++pose) {
    for (int i = 0; i < model->nq; ++i) {
      const double low = model->jnt_range[2 * i], high = model->jnt_range[2 * i + 1];
      EXPECT_NEAR(urdf->jnt_range[2 * i], low, 1e-4);
      EXPECT_NEAR(urdf->jnt_range[2 * i + 1], high, 1e-4);
      a->qpos[i] = b->qpos[i] = low + (high - low) * share(random);
      a->qvel[i] = b->qvel[i] = i < 7 ? share(random) - 0.5 : 0.0;
    }
    mj_forward(urdf.get(), a.get());
    mj_forward(model.get(), b.get());
    mjtNum mass_a[81], mass_b[81];
    mj_fullM(urdf.get(), a.get(), mass_a);
    mj_fullM(model.get(), b.get(), mass_b);
    for (int i = 0; i < model->nv; ++i) EXPECT_NEAR(a->qfrc_bias[i], b->qfrc_bias[i], 1e-4);
    for (int i = 0; i < 81; ++i) EXPECT_NEAR(mass_a[i], mass_b[i], 1e-4);
  }
}

TEST(Link, DeliversAfterDelayAndLosesTheRightShare) {
  Link link({0.0, 0.010, 0.0}, 1);
  link.push(0.0, {1});
  EXPECT_TRUE(link.pop(0.009).empty());
  EXPECT_EQ(link.pop(0.010).size(), 1U);

  Link lossy({0.2, 0.0, 0.0}, 1);
  for (int i = 0; i < 10000; ++i) lossy.push(0.0, {1});
  EXPECT_NEAR(static_cast<double>(lossy.pop(0.0).size()), 8000, 200);
}

TEST(Link, JitterChangesOrder) {
  Link link({0.0, 0.0, 0.010}, 1);
  for (std::uint8_t i = 0; i < 100; ++i) link.push(0.002 * i, {i});
  const auto packets = link.pop(1.0);
  ASSERT_EQ(packets.size(), 100U);
  EXPECT_FALSE(std::is_sorted(packets.begin(), packets.end()));
}

}  // namespace
}  // namespace arm_sim
