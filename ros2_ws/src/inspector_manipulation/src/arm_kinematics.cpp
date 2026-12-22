// Arm kinematics: a two link triangle in the vertical plane that the base joint turns

#include "inspector_manipulation/arm_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <vector>

namespace inspector_manipulation
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
// Joints further apart than this between two points on a line swing the hand off it (rad)
constexpr double kMaxJump = 0.2;

// Largest difference between two sets of joint angles (rad)
double jump(const JointAngles & a, const JointAngles & b)
{
  double largest = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    largest = std::max(largest, std::abs(a[i] - b[i]));
  }
  return largest;
}

}  // namespace

ArmKinematics::ArmKinematics(const ArmGeometry & geometry, const JointLimits & limits)
: geometry_(geometry), limits_(limits),
  upper_arm_(std::hypot(geometry.upper_arm_x, geometry.upper_arm_z)),
  upper_arm_lean_(std::atan2(geometry.upper_arm_x, geometry.upper_arm_z))
{
  if (!(upper_arm_ > 0.0) || !(geometry.forearm > 0.0) || !(geometry.hand > 0.0)) {
    throw std::invalid_argument("ArmKinematics: link lengths must be above 0");
  }
  for (std::size_t i = 0; i < limits.lower.size(); ++i) {
    if (!(limits.lower[i] < limits.upper[i])) {
      throw std::invalid_argument("ArmKinematics: lower joint limit is not below the upper one");
    }
  }
}

std::optional<JointAngles> ArmKinematics::solve(const GripperPose & pose) const
{
  const double ahead = pose.x - geometry_.base_x;
  const double aside = pose.y - geometry_.base_y;
  const double turn = std::atan2(aside, ahead);

  // Wrist seen from the shoulder, in the plane the arm bends in
  const double wrist_r = std::hypot(ahead, aside) - geometry_.hand * std::cos(pose.pitch);
  const double wrist_z = pose.z - geometry_.shoulder_z + geometry_.hand * std::sin(pose.pitch);
  const double reach = std::hypot(wrist_r, wrist_z);
  const double forearm = geometry_.forearm;
  const double cos_bend = (reach * reach - upper_arm_ * upper_arm_ - forearm * forearm) /
    (2.0 * upper_arm_ * forearm);
  // Written so that NaN is refused too
  if (!(std::abs(cos_bend) <= 1.0)) {
    return std::nullopt;
  }

  for (const double bend : {std::acos(cos_bend), -std::acos(cos_bend)}) {
    // Lean of each link forward from vertical
    const double upper_lean = std::atan2(wrist_r, wrist_z) -
      std::atan2(forearm * std::sin(bend), upper_arm_ + forearm * std::cos(bend));
    const double forearm_lean = upper_lean + bend;

    JointAngles joints{};
    joints[0] = turn;
    joints[1] = std::remainder(upper_lean - upper_arm_lean_, 2.0 * kPi);
    joints[2] = std::remainder(forearm_lean - kPi / 2.0 - joints[1], 2.0 * kPi);
    joints[3] = std::remainder(pose.pitch - joints[1] - joints[2], 2.0 * kPi);
    if (withinLimits(joints)) {
      return joints;
    }
  }
  return std::nullopt;
}

GripperPose ArmKinematics::poseOf(const JointAngles & joints) const
{
  const double upper_lean = joints[1] + upper_arm_lean_;
  const double forearm_pitch = joints[1] + joints[2];
  const double pitch = forearm_pitch + joints[3];
  const double r = upper_arm_ * std::sin(upper_lean) +
    geometry_.forearm * std::cos(forearm_pitch) + geometry_.hand * std::cos(pitch);
  const double z = upper_arm_ * std::cos(upper_lean) -
    geometry_.forearm * std::sin(forearm_pitch) - geometry_.hand * std::sin(pitch);
  return {
    geometry_.base_x + r * std::cos(joints[0]), geometry_.base_y + r * std::sin(joints[0]),
    geometry_.shoulder_z + z, std::remainder(pitch, 2.0 * kPi)};
}

std::vector<JointAngles> ArmKinematics::straightLine(
  const GripperPose & from, const GripperPose & to, double step_m) const
{
  if (!(step_m > 0.0)) {
    return {};
  }
  const double length = std::hypot(to.x - from.x, to.y - from.y, to.z - from.z);
  // Rounding must not add a step when the length is a whole number of them
  const int steps = std::max(1, static_cast<int>(std::ceil(length / step_m - 1e-6)));
  std::vector<JointAngles> line;
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    const auto joints = solve(
      {from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), from.z + t * (to.z - from.z),
        from.pitch + t * (to.pitch - from.pitch)});
    if (!joints || (!line.empty() && jump(line.back(), *joints) > kMaxJump)) {
      return {};
    }
    line.push_back(*joints);
  }
  return line;
}

GripperPose ArmKinematics::backedOff(const GripperPose & pose, double distance_m) const
{
  const double turn = std::atan2(pose.y - geometry_.base_y, pose.x - geometry_.base_x);
  return {
    pose.x - distance_m * std::cos(turn), pose.y - distance_m * std::sin(turn), pose.z,
    pose.pitch};
}

bool ArmKinematics::withinLimits(const JointAngles & joints) const
{
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!(joints[i] >= limits_.lower[i] && joints[i] <= limits_.upper[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace inspector_manipulation
