// MoveIt arm: plans free moves with OMPL, times straight ones itself, and keeps the planning scene

#include "moveit_arm.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Eigen/Geometry"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/robot_model/robot_model.hpp"
#include "moveit/robot_state/robot_state.hpp"
#include "moveit/robot_trajectory/robot_trajectory.hpp"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.hpp"
#include "moveit_msgs/msg/attached_collision_object.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

namespace inspector_manipulation
{

namespace
{

// Names from the arm model and config/inspector_arm.srdf
constexpr char kArmGroup[] = "arm";
constexpr char kGripperLink[] = "end_effector_link";
constexpr char kLeftFinger[] = "gripper_left_joint";
constexpr char kRightFinger[] = "gripper_right_joint";
constexpr char kCarriedBox[] = "carried_box";
// Taken off the top and bottom of a carried box for the planner (m)
constexpr double kTouchGap = 0.003;
const std::array<std::string, 4> kArmJoints{"joint1", "joint2", "joint3", "joint4"};
const std::vector<std::string> kGripperLinks{
  "gripper_left_link", "gripper_right_link", "link5", "wrist_camera_link"};

using moveit_msgs::msg::CollisionObject;

// Robot model -> kinematics in the model's root frame, base_footprint
// Throws std::runtime_error if a joint is missing
ArmKinematics makeKinematics(const moveit::core::RobotModelConstPtr & model)
{
  const auto offset = [&](const std::string & joint) -> Eigen::Vector3d {
      const auto * j = model->getJointModel(joint);
      if (!j) {throw std::runtime_error("robot model has no joint " + joint);}
      return j->getChildLinkModel()->getJointOriginTransform().translation();
    };
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.update();
  const Eigen::Vector3d base = state.getGlobalLinkTransform("link2").translation();
  const Eigen::Vector3d elbow = offset("joint3");

  ArmGeometry geometry;
  geometry.base_x = base.x();
  geometry.base_y = base.y();
  geometry.shoulder_z = base.z() + offset("joint2").z();
  geometry.upper_arm_x = elbow.x();
  geometry.upper_arm_z = elbow.z();
  geometry.forearm = offset("joint4").x();
  geometry.hand = offset("end_effector_joint").x();

  JointLimits limits;
  for (std::size_t i = 0; i < kArmJoints.size(); ++i) {
    const auto & bounds = model->getVariableBounds(kArmJoints[i]);
    limits.lower[i] = bounds.min_position_;
    limits.upper[i] = bounds.max_position_;
  }
  return ArmKinematics(geometry, limits);
}

geometry_msgs::msg::Pose at(double x, double y, double z)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

CollisionObject solidBox(
  const std::string & id, const std::string & frame, const geometry_msgs::msg::Pose & pose,
  double size_x, double size_y, double size_z)
{
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  shape.dimensions = {size_x, size_y, size_z};
  CollisionObject object;
  object.id = id;
  object.header.frame_id = frame;
  object.pose = at(0.0, 0.0, 0.0);
  object.primitives.push_back(shape);
  object.primitive_poses.push_back(pose);
  object.operation = CollisionObject::ADD;
  return object;
}

// Joint state message -> positions, empty unless it holds all of the arm's joints
// The wheels report on the same topic in messages of their own
std::optional<JointPositions> readJoints(
  const sensor_msgs::msg::JointState & msg, rcl_clock_type_t clock)
{
  const auto position = [&msg](const std::string & joint) -> std::optional<double> {
      const auto name = std::find(msg.name.begin(), msg.name.end(), joint);
      const auto i = static_cast<std::size_t>(name - msg.name.begin());
      const bool found = name != msg.name.end() && i < msg.position.size();
      return found ? std::optional(msg.position[i]) : std::nullopt;
    };
  JointPositions joints;
  for (std::size_t i = 0; i < kArmJoints.size(); ++i) {
    const auto angle = position(kArmJoints[i]);
    if (!angle) {return std::nullopt;}
    joints.arm[i] = *angle;
  }
  const auto left = position(kLeftFinger);
  const auto right = position(kRightFinger);
  if (!left || !right) {return std::nullopt;}
  joints.fingers = (*left + *right) / 2.0;
  joints.stamp = rclcpp::Time(msg.header.stamp, clock);
  return joints;
}

// Returns false if condition is not true within timeout_s (wall time) or before a shutdown
bool waitUntil(const std::function<bool()> & condition, double timeout_s)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (!condition()) {
    if (!rclcpp::ok() || std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

// Same for the result of a future, which keep_waiting returning false also gives up on
template<typename Future>
bool waitFor(
  const Future & future, double timeout_s, const std::function<bool()> & keep_waiting)
{
  const auto done = [&future]() {
      return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    };
  waitUntil([&]() {return done() || !keep_waiting();}, timeout_s);
  return done();
}

}  // namespace

MoveItArm::MoveItArm(const rclcpp::Node::SharedPtr & node, MoveItArmConfig config)
: node_(node), config_(std::move(config)), move_group_(node, kArmGroup)
{
  if (config_.box_size_m.size() != 3) {
    throw std::runtime_error("box_size_m needs width, depth and height");
  }
  kinematics_ = std::make_unique<ArmKinematics>(makeKinematics(move_group_.getRobotModel()));
  move_group_.setMaxVelocityScalingFactor(config_.free_speed);
  move_group_.setMaxAccelerationScalingFactor(config_.free_speed);
  move_group_.setPlanningTime(3.0);
  move_group_.setNumPlanningAttempts(4);

  gripper_ = rclcpp_action::create_client<GripperCommand>(node_, "gripper_command");
  executor_ = rclcpp_action::create_client<ExecuteTrajectory>(node_, "execute_trajectory");
  planner_ = node_->create_client<GetMotionPlan>("plan_kinematic_path");
  scene_ = node_->create_client<ApplyPlanningScene>("apply_planning_scene");
  detector_ = node_->create_client<DetectBoxes>("detect_boxes");
  joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 10,
    [latest = latest_joints_, clock = node_->get_clock()->get_clock_type()](
      const sensor_msgs::msg::JointState & msg) {
      if (const auto joints = readJoints(msg, clock)) {
        const std::lock_guard lock(latest->mutex);
        latest->positions = joints;
      }
    });
}

bool MoveItArm::moveTo(const GripperPose & pose, bool even_canceled)
{
  // In this order, so that a cancel at the same moment shows in one or the other
  const int cancels = cancels_;
  if (canceled_ && !even_canceled) {
    return false;
  }
  const auto joints = kinematics_->solve(pose);
  if (!joints) {
    RCLCPP_WARN(
      node_->get_logger(), "Pose (%.3f, %.3f, %.3f) is out of reach", pose.x, pose.y, pose.z);
    return false;
  }
  move_group_.setStartStateToCurrentState();
  if (!move_group_.setJointValueTarget(std::vector<double>(joints->begin(), joints->end()))) {
    return false;
  }
  // MoveGroupInterface's own plan and execute wait forever if move_group dies
  const auto request = std::make_shared<GetMotionPlan::Request>();
  move_group_.constructMotionPlanRequest(request->motion_plan_request);
  const auto response = call(*planner_, request);
  if (!response) {
    return false;
  }
  const auto & plan = response->motion_plan_response;
  if (plan.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    RCLCPP_WARN(node_->get_logger(), "No path to (%.3f, %.3f, %.3f): MoveIt error %d",
      pose.x, pose.y, pose.z, plan.error_code.val);
    return false;
  }
  return execute(plan.trajectory, cancels);
}

bool MoveItArm::execute(const moveit_msgs::msg::RobotTrajectory & trajectory, int cancels)
{
  ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;
  if (!run<ExecuteTrajectory>(*executor_, goal, [&]() {return cancels_ == cancels;})) {
    return false;
  }
  // The controller reports success within its tolerance, while the joints still close the last gap
  const auto settled = node_->now() + rclcpp::Duration::from_seconds(config_.settle_s);
  return waitUntil([&]() {return node_->now() >= settled;}, config_.response_timeout_s);
}

bool MoveItArm::moveStraight(const GripperPose & pose, bool even_canceled)
{
  // Same order as in moveTo
  const int cancels = cancels_;
  if (canceled_ && !even_canceled) {
    return false;
  }
  const auto start = currentJoints();
  if (!start) {
    return false;
  }
  const auto line = kinematics_->straightLine(
    kinematics_->poseOf(start->arm), pose, config_.straight_step_m);
  if (line.empty()) {
    RCLCPP_WARN(node_->get_logger(), "No straight line to (%.3f, %.3f, %.3f)",
      pose.x, pose.y, pose.z);
    return false;
  }

  robot_trajectory::RobotTrajectory trajectory(move_group_.getRobotModel(), kArmGroup);
  moveit::core::RobotState state(move_group_.getRobotModel());
  state.setToDefaultValues();
  for (const auto & joints : line) {
    state.setJointGroupPositions(kArmGroup, joints.data());
    trajectory.addSuffixWayPoint(state, 0.0);
  }
  const trajectory_processing::TimeOptimalTrajectoryGeneration timing;
  if (!timing.computeTimeStamps(trajectory, config_.straight_speed, config_.straight_speed)) {
    return false;
  }
  moveit_msgs::msg::RobotTrajectory message;
  trajectory.getRobotTrajectoryMsg(message);
  return execute(message, cancels);
}

bool MoveItArm::openGripper()
{
  if (!moveGripper(config_.open_position_m)) {
    return false;
  }
  // Fingers that jam also end the movement as a success
  const auto fingers = fingerPosition();
  return fingers && *fingers > config_.open_position_m - config_.open_tolerance_m;
}

bool MoveItArm::closeGripper()
{
  if (!moveGripper(config_.closed_position_m)) {
    return false;
  }
  // Both fingers keep pushing at full force from here, and the pair drifts sideways with the box
  // Holding the left one just inside where it stopped gives the right one something to press on
  const auto stopped_at = fingerPosition();
  return stopped_at &&
         moveGripper(std::max(*stopped_at - config_.squeeze_m, config_.closed_position_m));
}

bool MoveItArm::moveGripper(double position_m)
{
  GripperCommand::Goal goal;
  goal.command.position = position_m;
  // Stopping early on a box counts as success, so PickPlace has to look at the fingers
  return run<GripperCommand>(*gripper_, goal, []() {return true;});
}

std::optional<JointPositions> MoveItArm::currentJoints()
{
  const auto asked = node_->now();
  std::optional<JointPositions> joints;
  const auto measured = [&]() {
      const std::lock_guard lock(latest_joints_->mutex);
      joints = latest_joints_->positions;
      return joints && joints->stamp >= asked;
    };
  if (!waitUntil(measured, config_.joints_timeout_s)) {
    RCLCPP_ERROR(node_->get_logger(), "No joint states from the arm");
    return std::nullopt;
  }
  return joints;
}

std::optional<double> MoveItArm::fingerPosition()
{
  const auto joints = currentJoints();
  return joints ? std::optional(joints->fingers) : std::nullopt;
}

std::optional<std::vector<Box>> MoveItArm::findBoxes()
{
  const auto response = call(*detector_, std::make_shared<DetectBoxes::Request>());
  if (!response) {
    return std::nullopt;
  }
  if (!response->success) {
    RCLCPP_ERROR(node_->get_logger(), "Box detector: %s", response->message.c_str());
    return std::nullopt;
  }
  std::vector<Box> boxes;
  for (const auto & box : response->boxes) {
    RCLCPP_INFO(node_->get_logger(), "Seen: %s box at x = %.3f m, y = %.3f m",
      box.colour.c_str(), box.position.x, box.position.y);
    boxes.push_back({box.colour, box.position.x, box.position.y, box.position.z});
  }
  return boxes;
}

bool MoveItArm::setObstacles(const std::vector<Box> & boxes)
{
  // Wider and deeper than the arm can reach, so only the edge facing the robot matters
  constexpr double kDepth = 0.6;
  constexpr double kWidth = 1.8;
  constexpr double kBoardThickness = 0.02;
  const double middle = config_.cabinet_x_m + kDepth / 2.0;
  obstacles_ = {
    solidBox(
      "cabinet", config_.base_frame, at(middle, 0.0, config_.cabinet_height_m / 2.0),
      kDepth, kWidth, config_.cabinet_height_m),
    solidBox(
      "board", config_.base_frame, at(middle, 0.0, config_.board_height_m),
      kDepth, kWidth, kBoardThickness)};
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    obstacles_.push_back(
      boxObject(
        "box_" + std::to_string(i), config_.base_frame, boxes[i].x, boxes[i].y, boxes[i].z));
  }
  return sendScene();
}

bool MoveItArm::setCarrying(bool carrying)
{
  carrying_ = carrying;
  return sendScene();
}

bool MoveItArm::clearScene()
{
  obstacles_.clear();
  return sendScene();
}

bool MoveItArm::sendScene()
{
  const auto request = std::make_shared<ApplyPlanningScene::Request>();
  auto & scene = request->scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;

  // An empty id stands for all objects; what is detached turns into an obstacle until the next step
  moveit_msgs::msg::AttachedCollisionObject detach;
  detach.object.operation = CollisionObject::REMOVE;
  scene.robot_state.attached_collision_objects.push_back(detach);
  if (carrying_) {
    // Box centre as seen from the point between the fingertips when they closed
    moveit_msgs::msg::AttachedCollisionObject attach;
    attach.link_name = kGripperLink;
    // Less high than it is, or a box still standing on the cabinet would count as a collision
    attach.object = solidBox(
      kCarriedBox, kGripperLink,
      at(0.0, 0.0, config_.box_size_m[2] / 2.0 - config_.grasp_height_m),
      config_.box_size_m[0], config_.box_size_m[1], config_.box_size_m[2] - 2.0 * kTouchGap);
    attach.touch_links = kGripperLinks;
    scene.robot_state.attached_collision_objects.push_back(attach);
  }

  CollisionObject remove;
  remove.operation = CollisionObject::REMOVE;
  scene.world.collision_objects.push_back(remove);
  scene.world.collision_objects.insert(
    scene.world.collision_objects.end(), obstacles_.begin(), obstacles_.end());

  const auto response = call(*scene_, request);
  return response && response->success;
}

void MoveItArm::cancel()
{
  canceled_ = true;
  ++cancels_;
}

template<typename Service>
typename Service::Response::SharedPtr MoveItArm::call(
  rclcpp::Client<Service> & client, const typename Service::Request::SharedPtr & request)
{
  const auto ready = [&client]() {return client.service_is_ready();};
  if (!ready()) {
    RCLCPP_ERROR(node_->get_logger(), "%s is not running", client.get_service_name());
    return nullptr;
  }
  auto answer = client.async_send_request(request);
  if (!waitFor(answer, config_.response_timeout_s, ready)) {
    client.remove_pending_request(answer);
    RCLCPP_ERROR(node_->get_logger(), "No answer from %s", client.get_service_name());
    return nullptr;
  }
  return answer.get();
}

template<typename Action>
bool MoveItArm::run(
  rclcpp_action::Client<Action> & client, const typename Action::Goal & goal,
  const std::function<bool()> & keep_going)
{
  const auto ready = [&client]() {return client.action_server_is_ready();};
  if (!ready() || !keep_going()) {
    return false;
  }
  auto sent = client.async_send_goal(goal);
  if (!waitFor(sent, config_.response_timeout_s, ready)) {
    RCLCPP_ERROR(node_->get_logger(), "No answer from the arm or gripper controller");
    // It may still start on the goal
    if (rclcpp::ok()) {client.async_cancel_all_goals();}
    return false;
  }
  const auto handle = sent.get();
  if (!handle) {
    return false;
  }
  auto finished = client.async_get_result(handle);
  if (!waitFor(
      finished, config_.move_timeout_s, [&]() {return ready() && keep_going();}))
  {
    if (!rclcpp::ok()) {
      return false;
    }
    // The next movement must not start before this one has ended
    try {
      client.async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // It ended by itself just now
      return false;
    }
    waitFor(finished, config_.response_timeout_s, ready);
    return false;
  }
  return finished.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

CollisionObject MoveItArm::boxObject(
  const std::string & id, const std::string & frame, double x, double y, double z) const
{
  return solidBox(
    id, frame, at(x, y, z), config_.box_size_m[0], config_.box_size_m[1], config_.box_size_m[2]);
}

}  // namespace inspector_manipulation
