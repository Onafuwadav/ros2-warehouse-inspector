// Unit tests for ArmKinematics, checked against positions worked out by hand and a joint chain

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <stdexcept>

#include "inspector_manipulation/arm_kinematics.hpp"

using inspector_manipulation::ArmGeometry;
using inspector_manipulation::ArmKinematics;
using inspector_manipulation::GripperPose;
using inspector_manipulation::JointAngles;
using inspector_manipulation::JointLimits;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTight = 1e-9;

ArmGeometry geometry()
{
  ArmGeometry g;
  g.base_x = 0.072;
  g.base_y = 0.0;
  g.shoulder_z = 0.36;
  g.upper_arm_x = 0.024;
  g.upper_arm_z = 0.128;
  g.forearm = 0.124;
  g.hand = 0.126;
  return g;
}

JointLimits limits()
{
  return {{-kPi, -1.5, -1.5, -1.7}, {kPi, 1.5, 1.4, 1.97}};
}

ArmKinematics arm() {return ArmKinematics(geometry(), limits());}

// Rotates x, z by a pitch about y (rad), the way each joint of the real arm turns
std::array<double, 2> pitched(double x, double z, double pitch)
{
  return {x * std::cos(pitch) + z * std::sin(pitch), -x * std::sin(pitch) + z * std::cos(pitch)};
}

// Adds the links up one joint at a time, without the closed form used by the class
GripperPose chain(const JointAngles & q)
{
  const auto g = geometry();
  const auto upper = pitched(g.upper_arm_x, g.upper_arm_z, q[1]);
  const auto fore = pitched(g.forearm, 0.0, q[1] + q[2]);
  const auto hand = pitched(g.hand, 0.0, q[1] + q[2] + q[3]);
  const double r = upper[0] + fore[0] + hand[0];
  return {
    g.base_x + r * std::cos(q[0]), g.base_y + r * std::sin(q[0]),
    g.shoulder_z + upper[1] + fore[1] + hand[1], q[1] + q[2] + q[3]};
}

void expectSame(const GripperPose & a, const GripperPose & b)
{
  EXPECT_NEAR(a.x, b.x, kTight);
  EXPECT_NEAR(a.y, b.y, kTight);
  EXPECT_NEAR(a.z, b.z, kTight);
  // Angles a full turn apart are the same direction
  EXPECT_NEAR(std::remainder(a.pitch - b.pitch, 2.0 * kPi), 0.0, kTight);
}

}  // namespace

TEST(ArmKinematics, ZeroAnglesPointTheArmStraightAhead)
{
  const auto pose = arm().poseOf({0.0, 0.0, 0.0, 0.0});
  // Base 0.072 + elbow 0.024 + forearm 0.124 + hand 0.126, at shoulder height + 0.128
  expectSame(pose, {0.346, 0.0, 0.488, 0.0});
}

TEST(ArmKinematics, ForwardMatchesTheJointChain)
{
  for (const JointAngles & q : {
    JointAngles{0.3, 0.4, -0.2, 0.5}, JointAngles{-1.2, -1.1, 0.9, -0.7},
    JointAngles{2.8, 1.4, -1.5, 1.9}})
  {
    expectSame(arm().poseOf(q), chain(q));
  }
}

TEST(ArmKinematics, ForwardKeepsThePitchWithinHalfATurn)
{
  EXPECT_NEAR(arm().poseOf({0.0, 1.4, 1.3, 1.9}).pitch, 4.6 - 2.0 * kPi, kTight);
}

TEST(ArmKinematics, SolvedAnglesReachThePose)
{
  const auto kinematics = arm();
  int solved = 0;
  for (double x = 0.20; x < 0.42; x += 0.03) {
    for (double y = -0.15; y < 0.16; y += 0.05) {
      for (const double z : {0.42, 0.45, 0.50}) {
        for (const double pitch : {-0.2, 0.0, 0.6}) {
          const GripperPose pose{x, y, z, pitch};
          if (const auto joints = kinematics.solve(pose)) {
            expectSame(chain(*joints), pose);
            ++solved;
          }
        }
      }
    }
  }
  // Most of this block is where boxes stand, so a solver that gives up would fail here
  EXPECT_GT(solved, 300);
}

TEST(ArmKinematics, ReachesEverySlotOfACabinet)
{
  for (const double y : {-0.12, 0.0, 0.12}) {
    EXPECT_TRUE(arm().solve({0.37, y, 0.445, 0.0})) << "slot at y = " << y;
  }
}

TEST(ArmKinematics, RefusesPosesOutOfReach)
{
  EXPECT_FALSE(arm().solve({0.60, 0.0, 0.445, 0.0}));
  // Wrist on the shoulder joint, closer than the two links can fold
  EXPECT_FALSE(arm().solve({0.072 + 0.126, 0.0, 0.36, 0.0}));
  EXPECT_FALSE(arm().solve({std::nan(""), 0.0, 0.445, 0.0}));
}

TEST(ArmKinematics, RefusesAnglesBeyondALimit)
{
  auto tight = limits();
  tight.lower[0] = -0.1;
  tight.upper[0] = 0.1;
  const ArmKinematics kinematics(geometry(), tight);
  EXPECT_TRUE(kinematics.solve({0.37, 0.0, 0.445, 0.0}));
  EXPECT_FALSE(kinematics.solve({0.37, 0.12, 0.445, 0.0}));
}

TEST(ArmKinematics, UsesTheElbowDownWhenUpIsBlocked)
{
  const GripperPose pose{0.33, 0.0, 0.45, 0.0};
  const auto up = arm().solve(pose);
  ASSERT_TRUE(up);
  auto blocked = limits();
  blocked.lower[1] = (*up)[1] + 0.05;
  blocked.lower[2] = -kPi;
  blocked.upper[2] = kPi;
  blocked.lower[3] = -kPi;
  blocked.upper[3] = kPi;
  blocked.upper[1] = kPi;
  const auto down = ArmKinematics(geometry(), blocked).solve(pose);
  ASSERT_TRUE(down);
  EXPECT_GT((*down)[1], (*up)[1]);
  expectSame(chain(*down), pose);
}

TEST(ArmKinematics, StraightLineStaysOnTheLine)
{
  const GripperPose from{0.29, 0.05, 0.445, 0.0};
  const GripperPose to{0.37, 0.05, 0.445, 0.0};
  const auto line = arm().straightLine(from, to, 0.01);
  ASSERT_EQ(line.size(), 9U);
  expectSame(chain(line.front()), from);
  expectSame(chain(line.back()), to);
  for (std::size_t i = 0; i < line.size(); ++i) {
    expectSame(chain(line[i]), {0.29 + 0.01 * static_cast<double>(i), 0.05, 0.445, 0.0});
  }
}

TEST(ArmKinematics, StraightLineWithoutLengthHoldsStill)
{
  const GripperPose pose{0.33, 0.0, 0.45, 0.0};
  const auto line = arm().straightLine(pose, pose, 0.01);
  ASSERT_EQ(line.size(), 2U);
  EXPECT_EQ(line[0], line[1]);
}

TEST(ArmKinematics, StraightLineOutOfReachIsEmpty)
{
  EXPECT_TRUE(arm().straightLine({0.33, 0, 0.45, 0}, {0.60, 0, 0.45, 0}, 0.01).empty());
  EXPECT_TRUE(arm().straightLine({0.33, 0, 0.45, 0}, {0.35, 0, 0.45, 0}, 0.0).empty());
}

TEST(ArmKinematics, StraightLineThatSwingsTheArmAroundIsEmpty)
{
  // Passes the base joint's axis on the way, where the base has to turn by half a circle
  const GripperPose left{0.072, 0.15, 0.55, 0.0};
  const GripperPose right{0.072, -0.15, 0.55, 0.0};
  ASSERT_TRUE(arm().solve(left));
  ASSERT_TRUE(arm().solve({0.072, 0.001, 0.55, 0.0}));
  EXPECT_TRUE(arm().straightLine(left, right, 0.004).empty());
}

TEST(ArmKinematics, BackingOffMovesTowardsTheBaseJoint)
{
  // 3, 4, 5 triangle seen from the base joint at (0.072, 0)
  const auto pose = arm().backedOff({0.072 + 0.15, 0.20, 0.45, 0.1}, 0.05);
  expectSame(pose, {0.072 + 0.12, 0.16, 0.45, 0.1});
}

TEST(ArmKinematics, RejectsAModelThatCannotWork)
{
  auto g = geometry();
  g.hand = 0.0;
  EXPECT_THROW(ArmKinematics(g, limits()), std::invalid_argument);
  auto l = limits();
  l.lower[2] = l.upper[2];
  EXPECT_THROW(ArmKinematics(geometry(), l), std::invalid_argument);
}
