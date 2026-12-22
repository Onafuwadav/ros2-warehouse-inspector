// Steps of picking a box up and putting it down, with retries, without ROS or MoveIt

#ifndef INSPECTOR_MANIPULATION__PICK_PLACE_HPP_
#define INSPECTOR_MANIPULATION__PICK_PLACE_HPP_

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "inspector_manipulation/arm_kinematics.hpp"

namespace inspector_manipulation
{

struct Box
{
  std::string colour;
  // Centre, in the frame gripper poses are given in (m)
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// What PickPlace needs from the robot; every call returns once the movement has ended
class Arm
{
public:
  virtual ~Arm() = default;

  // Around obstacles, by whatever path the planner finds; false if the arm did not get there
  virtual bool moveTo(const GripperPose & pose) = 0;
  // Along a straight line without looking for obstacles, for the last few centimetres to a box
  virtual bool moveStraight(const GripperPose & pose) = 0;
  virtual bool openGripper() = 0;
  // Closes until the fingers meet or a box stops them
  virtual bool closeGripper() = 0;
  // Position of the fingers (m, larger = further open), empty if unknown
  virtual std::optional<double> fingerPosition() = 0;
  // Boxes on the shelf or bay in front of the robot, empty if the detector gave no answer
  virtual std::optional<std::vector<Box>> findBoxes() = 0;

  // Boxes that moveTo has to stay clear of; false if the planner did not take them
  virtual bool setObstacles(const std::vector<Box> & boxes) = 0;
  // Whether moveTo has to keep a box in the gripper clear of everything as well; false as above
  virtual bool setCarrying(bool carrying) = 0;
  // true once the caller no longer wants the result
  virtual bool canceled() const = 0;
};

struct PickPlaceConfig
{
  int max_attempts = 3;
  // Where the wrist camera sees the whole width the arm can reach
  GripperPose look;
  // Arm folded over the robot, for driving
  GripperPose tuck;
  double surface_z_m = 0.4;
  // Fingertips above the surface when they close, a little above the middle of a box
  double grasp_height_m = 0.045;
  double approach_m = 0.08;
  double lift_m = 0.06;
  // Gap under a box when it is let go
  double release_gap_m = 0.004;
  // Fingers closed further than this have nothing between them
  double empty_finger_position_m = -0.006;

  // Slots to put boxes in: distance ahead of the robot, and sideways offsets from its middle
  double slot_x_m = 0.37;
  std::vector<double> slot_offsets_m{0.0};
  // Space the open fingers need from the slot centre to the centre of another box
  double slot_clearance_m = 0.1;
};

// Same values as the outcome constants in PickBox.action
enum class PickOutcome : std::uint8_t
{
  PICKED = 0,
  NOT_FOUND = 1,
  GRASP_FAILED = 2,
  ALREADY_HOLDING = 3,
  ARM_FAILED = 4,
  CANCELED = 5,
};

// Same values as the outcome constants in PlaceBox.action
enum class PlaceOutcome : std::uint8_t
{
  PLACED = 0,
  NOT_HOLDING = 1,
  NO_SPACE = 2,
  NOT_SEEN = 3,
  ARM_FAILED = 4,
  CANCELED = 5,
};

struct PickReport
{
  PickOutcome outcome = PickOutcome::ARM_FAILED;
  // Grasps tried
  int attempts = 0;
  std::string message;
};

struct PlaceReport
{
  PlaceOutcome outcome = PlaceOutcome::ARM_FAILED;
  std::string message;
};

class PickPlace
{
public:
  // Stage name and pick attempt (1 up, 0 while placing), sent as each stage starts
  using Progress = std::function<void (const std::string &, int)>;

  // arm has to outlive this object
  // Throws std::invalid_argument if there are no attempts or slots, or a set pose is out of reach
  PickPlace(PickPlaceConfig config, const ArmKinematics & kinematics, Arm & arm);

  // Both leave the arm tucked unless it stopped responding, whatever the outcome
  PickReport pick(const std::string & colour, const Progress & progress);
  PlaceReport place(const Progress & progress);

private:
  PickReport tryPick(const std::string & colour, int attempt, const Progress & progress);
  PlaceReport tryPlace(const Progress & progress);

  // Same as the calls of arm_, but false without moving after a cancel
  bool moveTo(const GripperPose & pose);
  bool moveStraight(const GripperPose & pose);
  // true if the gripper was closed before and has something between its fingers
  bool holding();
  // Folds the arm even after a cancel, since the robot must not drive with it stretched out
  bool tuck();

  GripperPose graspPose(double x, double y) const;
  // Reachable box of that colour with the least turn of the arm
  std::optional<Box> chooseBox(const std::vector<Box> & boxes, const std::string & colour) const;
  // Free slot nearest the middle
  std::optional<GripperPose> chooseSlot(const std::vector<Box> & boxes) const;

  PickPlaceConfig config_;
  const ArmKinematics kinematics_;
  Arm & arm_;
  // Open fingers are also apart, so their position alone does not say whether they hold a box
  bool closed_ = false;
};

}  // namespace inspector_manipulation

#endif  // INSPECTOR_MANIPULATION__PICK_PLACE_HPP_
