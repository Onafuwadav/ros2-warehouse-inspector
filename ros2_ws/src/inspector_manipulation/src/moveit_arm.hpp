// Arm implementation on top of MoveIt, the gripper controller and the box detector

#ifndef MOVEIT_ARM_HPP_
#define MOVEIT_ARM_HPP_

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "inspector_interfaces/srv/detect_boxes.hpp"
#include "inspector_manipulation/arm_kinematics.hpp"
#include "inspector_manipulation/pick_place.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit/planning_scene_interface/planning_scene_interface.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace inspector_manipulation
{

struct MoveItArmConfig
{
  std::string base_frame = "base_footprint";
  double open_position_m = 0.019;
  double closed_position_m = -0.01;
  // How much further than where a box stopped the fingers to hold them
  double squeeze_m = 0.001;
  // Share of the joint speed and acceleration limits to use
  double free_speed = 0.5;
  double straight_speed = 0.15;
  double straight_step_m = 0.005;
  // Pause after each movement for the joints to come to rest (s)
  double settle_s = 0.3;
  // Longest wait for the gripper or the box detector to answer (s, wall time)
  double response_timeout_s = 30.0;

  // Box width, depth and height (m)
  std::vector<double> box_size_m{0.04, 0.04, 0.07};
  double grasp_height_m = 0.045;
  // Cabinet as an obstacle: its front ahead of the robot, height, and the shelf board above (m)
  double cabinet_x_m = 0.3;
  double cabinet_height_m = 0.4;
  double board_height_m = 0.8;
};

class MoveItArm : public Arm
{
public:
  // Reads link lengths and joint limits from the robot model, node has to be spinning elsewhere
  // Throws std::runtime_error if the robot model or move_group cannot be reached
  MoveItArm(const rclcpp::Node::SharedPtr & node, MoveItArmConfig config);

  const ArmKinematics & kinematics() const {return *kinematics_;}

  bool moveTo(const GripperPose & pose) override;
  bool moveStraight(const GripperPose & pose) override;
  bool openGripper() override;
  bool closeGripper() override;
  std::optional<double> fingerPosition() override;
  std::optional<std::vector<Box>> findBoxes() override;
  bool setObstacles(const std::vector<Box> & boxes) override;
  bool setCarrying(bool carrying) override;
  bool canceled() const override {return canceled_;}

  // Puts the cabinet in front of the robot into the planning scene, or takes everything out of it
  // Both return false if move_group did not take the change
  bool addCabinet();
  bool clearScene();

  // Stops the arm; the current pick or place gives up and folds the arm, which is still allowed
  void cancel();
  void clearCancel() {canceled_ = false;}

private:
  using GripperCommand = control_msgs::action::GripperCommand;
  using DetectBoxes = inspector_interfaces::srv::DetectBoxes;

  // Empty if the arm's joint positions are not known
  moveit::core::RobotStatePtr currentState();
  bool execute(const moveit_msgs::msg::RobotTrajectory & trajectory);
  bool moveGripper(double position_m);
  bool removeObjects(const std::vector<std::string> & ids);
  moveit_msgs::msg::CollisionObject boxObject(
    const std::string & id, const std::string & frame, double x, double y, double z) const;

  rclcpp::Node::SharedPtr node_;
  MoveItArmConfig config_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  std::unique_ptr<ArmKinematics> kinematics_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
  rclcpp::Client<DetectBoxes>::SharedPtr detector_;
  std::vector<std::string> obstacle_ids_;
  std::atomic<bool> canceled_{false};
};

}  // namespace inspector_manipulation

#endif  // MOVEIT_ARM_HPP_
