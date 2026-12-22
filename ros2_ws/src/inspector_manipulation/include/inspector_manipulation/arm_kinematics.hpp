// Closed form kinematics of the 4 joint arm: gripper position and pitch <-> joint angles

// Four joints cannot reach a free 6D pose, which is what MoveIt's own solvers are asked for
// The gripper always points away from the base joint, so x, y, z and pitch say it all

#ifndef INSPECTOR_MANIPULATION__ARM_KINEMATICS_HPP_
#define INSPECTOR_MANIPULATION__ARM_KINEMATICS_HPP_

#include <array>
#include <optional>
#include <vector>

namespace inspector_manipulation
{

// Joint angles (rad): base turn, shoulder, elbow, wrist
using JointAngles = std::array<double, 4>;

// Where the point between the fingertips is (m) and how far it looks down (rad, 0 = level)
struct GripperPose
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch = 0.0;
};

// Joint positions with every angle at 0, in the frame gripper poses are given in (m)
struct ArmGeometry
{
  // Base joint axis, and the height of the shoulder joint on it
  double base_x = 0.0;
  double base_y = 0.0;
  double shoulder_z = 0.0;
  // Shoulder to elbow, the elbow sits slightly in front of the shoulder
  double upper_arm_x = 0.0;
  double upper_arm_z = 0.0;
  // Elbow to wrist and wrist to the point between the fingertips, both straight ahead
  double forearm = 0.0;
  double hand = 0.0;
};

struct JointLimits
{
  JointAngles lower{};
  JointAngles upper{};
};

class ArmKinematics
{
public:
  // Throws std::invalid_argument for a length that is not positive or a lower limit above its upper
  ArmKinematics(const ArmGeometry & geometry, const JointLimits & limits);

  // Pose -> joint angles, elbow up if both fit; empty if out of reach or beyond a joint limit
  std::optional<JointAngles> solve(const GripperPose & pose) const;

  // Joint angles -> gripper pose, for any angles
  GripperPose poseOf(const JointAngles & joints) const;

  // Joint angles every step_m along the straight line between two poses, both ends included
  // Empty if a point on the way is out of reach or needs a jump, or if step_m is not above 0
  std::vector<JointAngles> straightLine(
    const GripperPose & from, const GripperPose & to, double step_m) const;

  // Pose moved distance_m towards the base joint, at the same height and pitch
  GripperPose backedOff(const GripperPose & pose, double distance_m) const;

private:
  bool withinLimits(const JointAngles & joints) const;

  ArmGeometry geometry_;
  JointLimits limits_;
  // Upper arm as a length and its lean forward from vertical (rad)
  double upper_arm_ = 0.0;
  double upper_arm_lean_ = 0.0;
};

}  // namespace inspector_manipulation

#endif  // INSPECTOR_MANIPULATION__ARM_KINEMATICS_HPP_
