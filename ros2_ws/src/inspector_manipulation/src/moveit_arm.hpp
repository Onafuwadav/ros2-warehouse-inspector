// Arm implementation on top of MoveIt, the gripper controller and the box detector

#ifndef MOVEIT_ARM_HPP_
#define MOVEIT_ARM_HPP_

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "inspector_interfaces/srv/detect_boxes.hpp"
#include "inspector_manipulation/arm_kinematics.hpp"
#include "inspector_manipulation/pick_place.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_motion_plan.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace inspector_manipulation
{

struct MoveItArmConfig
{
  std::string base_frame = "base_footprint";
  double open_position_m = 0.019;
  double closed_position_m = -0.01;
  // Fingers this much short of open_position_m still count as open
  double open_tolerance_m = 0.003;
  // How much further than where a box stopped the fingers to hold them
  double squeeze_m = 0.001;
  // Share of the joint speed and acceleration limits to use
  double free_speed = 0.5;
  double straight_speed = 0.15;
  double straight_step_m = 0.005;
  // Pause after each movement for the joints to come to rest (s)
  double settle_s = 0.3;
  // Longest waits for joint positions, an answer and the end of a movement (s, wall time)
  double joints_timeout_s = 5.0;
  double response_timeout_s = 30.0;
  double move_timeout_s = 90.0;

  // Box width, depth and height (m)
  std::vector<double> box_size_m{0.04, 0.04, 0.07};
  double grasp_height_m = 0.045;
  // Cabinet as an obstacle: its front ahead of the robot, height, and the shelf board above (m)
  double cabinet_x_m = 0.3;
  double cabinet_height_m = 0.4;
  double board_height_m = 0.8;
};

struct JointPositions
{
  JointAngles arm{};
  // Middle of both fingers, because the pair can sit a little to one side (m)
  double fingers = 0.0;
  rclcpp::Time stamp;
};

class MoveItArm : public Arm
{
public:
  // Waits for move_group as long as it takes, while node has to be spinning elsewhere
  // Throws std::runtime_error if the robot model is missing or lacks a joint, or box_size_m a value
  MoveItArm(const rclcpp::Node::SharedPtr & node, MoveItArmConfig config);

  const ArmKinematics & kinematics() const {return *kinematics_;}

  bool moveTo(const GripperPose & pose, bool even_canceled) override;
  bool moveStraight(const GripperPose & pose, bool even_canceled) override;
  bool openGripper() override;
  bool closeGripper() override;
  std::optional<double> fingerPosition() override;
  std::optional<std::vector<Box>> findBoxes() override;
  bool setObstacles(const std::vector<Box> & boxes) override;
  bool setCarrying(bool carrying) override;
  bool canceled() const override {return canceled_;}

  // Takes everything but a carried box out of the planning scene, false if move_group did not
  bool clearScene();

  // Stops the arm; the current pick or place gives up and folds the arm, which is still allowed
  void cancel();
  void clearCancel() {canceled_ = false;}

private:
  using GripperCommand = control_msgs::action::GripperCommand;
  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
  using ApplyPlanningScene = moveit_msgs::srv::ApplyPlanningScene;
  using DetectBoxes = inspector_interfaces::srv::DetectBoxes;
  using GetMotionPlan = moveit_msgs::srv::GetMotionPlan;

  // Positions measured after the call, empty if none arrive in time
  std::optional<JointPositions> currentJoints();
  // cancels is the count from when the movement was asked for; a later cancel stops it
  bool execute(const moveit_msgs::msg::RobotTrajectory & trajectory, int cancels);
  bool moveGripper(double position_m);
  // Sends the whole planning scene, so that a change that got lost before is made up for
  bool sendScene();

  // Request -> response, empty if the service is not there or does not answer in time
  template<typename Service>
  typename Service::Response::SharedPtr call(
    rclcpp::Client<Service> & client, const typename Service::Request::SharedPtr & request);
  // Runs a goal to its end, or cancels it once keep_going returns false
  // Returns false if it did not succeed or the server went away
  template<typename Action>
  bool run(
    rclcpp_action::Client<Action> & client, const typename Action::Goal & goal,
    const std::function<bool()> & keep_going);

  moveit_msgs::msg::CollisionObject boxObject(
    const std::string & id, const std::string & frame, double x, double y, double z) const;

  rclcpp::Node::SharedPtr node_;
  MoveItArmConfig config_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  std::unique_ptr<ArmKinematics> kinematics_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr executor_;
  rclcpp::Client<GetMotionPlan>::SharedPtr planner_;
  rclcpp::Client<ApplyPlanningScene>::SharedPtr scene_;
  rclcpp::Client<DetectBoxes>::SharedPtr detector_;

  // Written by the spinning thread, which may still do so while this object is destroyed
  struct LatestJoints
  {
    std::mutex mutex;
    std::optional<JointPositions> positions;
  };
  const std::shared_ptr<LatestJoints> latest_joints_ = std::make_shared<LatestJoints>();
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;

  // What the planning scene should hold
  std::vector<moveit_msgs::msg::CollisionObject> obstacles_;
  bool carrying_ = false;

  std::atomic<bool> canceled_{false};
  std::atomic<int> cancels_{0};
};

}  // namespace inspector_manipulation

#endif  // MOVEIT_ARM_HPP_
