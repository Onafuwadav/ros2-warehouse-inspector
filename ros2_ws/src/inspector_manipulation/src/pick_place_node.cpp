// ROS 2 node: picks up and puts down boxes at the station the robot is docked at

// Serves: pick_box, place_box, fold_arm
// Calls:  MoveIt's move_group, gripper_command, detect_boxes

// Each goal runs in its own thread, since a pick waits for the arm again and again

#include <atomic>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "inspector_interfaces/action/fold_arm.hpp"
#include "inspector_interfaces/action/pick_box.hpp"
#include "inspector_interfaces/action/place_box.hpp"
#include "inspector_manipulation/pick_place.hpp"
#include "moveit_arm.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace inspector_manipulation
{

using inspector_interfaces::action::FoldArm;
using inspector_interfaces::action::PickBox;
using inspector_interfaces::action::PlaceBox;

// The outcomes are cast from one to the other
static_assert(static_cast<int>(PickOutcome::PICKED) == PickBox::Result::PICKED);
static_assert(static_cast<int>(PickOutcome::NOT_FOUND) == PickBox::Result::NOT_FOUND);
static_assert(static_cast<int>(PickOutcome::GRASP_FAILED) == PickBox::Result::GRASP_FAILED);
static_assert(static_cast<int>(PickOutcome::ALREADY_HOLDING) == PickBox::Result::ALREADY_HOLDING);
static_assert(static_cast<int>(PickOutcome::ARM_FAILED) == PickBox::Result::ARM_FAILED);
static_assert(static_cast<int>(PickOutcome::CANCELED) == PickBox::Result::CANCELED);
static_assert(static_cast<int>(PickOutcome::NOT_FOLDED) == PickBox::Result::NOT_FOLDED);
static_assert(static_cast<int>(PlaceOutcome::PLACED) == PlaceBox::Result::PLACED);
static_assert(static_cast<int>(PlaceOutcome::NOT_HOLDING) == PlaceBox::Result::NOT_HOLDING);
static_assert(static_cast<int>(PlaceOutcome::NO_SPACE) == PlaceBox::Result::NO_SPACE);
static_assert(static_cast<int>(PlaceOutcome::NOT_SEEN) == PlaceBox::Result::NOT_SEEN);
static_assert(static_cast<int>(PlaceOutcome::ARM_FAILED) == PlaceBox::Result::ARM_FAILED);
static_assert(static_cast<int>(PlaceOutcome::CANCELED) == PlaceBox::Result::CANCELED);
static_assert(static_cast<int>(PlaceOutcome::NOT_FOLDED) == PlaceBox::Result::NOT_FOLDED);

// Parameter with x, y, z (m) and pitch (rad) -> gripper pose
GripperPose declarePose(rclcpp::Node & node, const std::string & name)
{
  const auto v = node.declare_parameter<std::vector<double>>(name);
  if (v.size() != 4) {
    throw std::invalid_argument(name + " needs x, y, z and pitch");
  }
  return {v[0], v[1], v[2], v[3]};
}

class PickPlaceServer
{
public:
  explicit PickPlaceServer(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    PickPlaceConfig steps;
    MoveItArmConfig arm;
    steps.max_attempts = static_cast<int>(
      node->declare_parameter<int>("max_attempts", steps.max_attempts));
    steps.look = declarePose(*node, "look_pose");
    steps.tuck = declarePose(*node, "tuck_pose");
    steps.surface_z_m = node->declare_parameter<double>("cabinet.height_m");
    steps.grasp_height_m = node->declare_parameter<double>("grasp_height_m", steps.grasp_height_m);
    steps.approach_m = node->declare_parameter<double>("approach_m", steps.approach_m);
    steps.lift_m = node->declare_parameter<double>("lift_m", steps.lift_m);
    steps.lift_back_m = node->declare_parameter<double>("lift_back_m", steps.lift_back_m);
    steps.release_gap_m = node->declare_parameter<double>("release_gap_m", steps.release_gap_m);
    steps.empty_finger_position_m = node->declare_parameter<double>(
      "empty_finger_position_m", steps.empty_finger_position_m);
    steps.slot_offsets_m = node->declare_parameter<std::vector<double>>("cabinet.slot_offsets_m");
    steps.slot_clearance_m = node->declare_parameter<double>(
      "slot_clearance_m", steps.slot_clearance_m);
    const double dock_distance = node->declare_parameter<double>("cabinet.dock_distance_m");
    steps.slot_x_m = dock_distance + node->declare_parameter<double>("cabinet.slot_depth_m");

    arm.open_position_m = node->declare_parameter<double>("open_position_m", arm.open_position_m);
    arm.closed_position_m = node->declare_parameter<double>(
      "closed_position_m", arm.closed_position_m);
    arm.free_speed = node->declare_parameter<double>("free_speed", arm.free_speed);
    arm.straight_speed = node->declare_parameter<double>("straight_speed", arm.straight_speed);
    arm.box_size_m = node->declare_parameter<std::vector<double>>("box_size_m");
    arm.grasp_height_m = steps.grasp_height_m;
    // Docking may leave the robot a little closer than planned
    arm.cabinet_x_m = dock_distance -
      node->declare_parameter<double>("dock_tolerance_m", 0.02);
    arm.cabinet_height_m = steps.surface_z_m;
    arm.board_height_m = node->declare_parameter<double>("cabinet.board_height_m");

    RCLCPP_INFO(node->get_logger(), "Waiting for move_group");
    arm_ = std::make_unique<MoveItArm>(node, arm);
    pick_place_ = std::make_unique<PickPlace>(steps, arm_->kinematics(), *arm_);

    pick_server_ = serve<PickBox>(
      "pick_box", [this](const auto & handle) {
        const auto report = pick_place_->pick(
          handle->get_goal()->colour, [&handle](const std::string & stage, int attempt) {
            auto feedback = std::make_shared<PickBox::Feedback>();
            feedback->stage = stage;
            feedback->attempt = static_cast<std::uint32_t>(attempt);
            handle->publish_feedback(feedback);
          });
        auto result = std::make_shared<PickBox::Result>();
        result->outcome = static_cast<std::uint8_t>(report.outcome);
        result->attempts = static_cast<std::uint32_t>(report.attempts);
        result->message = report.message;
        return std::pair{result, report.outcome == PickOutcome::PICKED};
      });
    place_server_ = serve<PlaceBox>(
      "place_box", [this](const auto & handle) {
        const auto report = pick_place_->place(
          [&handle](const std::string & stage, int) {
            auto feedback = std::make_shared<PlaceBox::Feedback>();
            feedback->stage = stage;
            handle->publish_feedback(feedback);
          });
        auto result = std::make_shared<PlaceBox::Result>();
        result->outcome = static_cast<std::uint8_t>(report.outcome);
        result->message = report.message;
        return std::pair{result, report.outcome == PlaceOutcome::PLACED};
      });
    fold_server_ = serve<FoldArm>(
      "fold_arm", [this](const auto &) {
        const bool folded = pick_place_->fold();
        auto result = std::make_shared<FoldArm::Result>();
        result->outcome = folded ? FoldArm::Result::FOLDED : FoldArm::Result::NOT_FOLDED;
        result->message = folded ? "folded the arm" : "the arm did not fold for driving";
        return std::pair{result, folded};
      });
    RCLCPP_INFO(node->get_logger(), "Ready to pick and place boxes");
  }

  ~PickPlaceServer()
  {
    // Every wait of the arm ends when ROS shuts down, and only that destroys the server
    if (worker_.joinable()) {worker_.join();}
  }

  PickPlaceServer(const PickPlaceServer &) = delete;
  PickPlaceServer & operator=(const PickPlaceServer &) = delete;

private:
  template<typename Action>
  using Handle = std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>;
  // Goal -> its result, and whether the goal was reached
  template<typename Action>
  using Work = std::function<std::pair<std::shared_ptr<typename Action::Result>, bool>(
        const Handle<Action> &)>;

  template<typename Action>
  typename rclcpp_action::Server<Action>::SharedPtr serve(
    const std::string & name, Work<Action> work)
  {
    return rclcpp_action::create_server<Action>(
      node_, name,
      [this, name](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename Action::Goal>) {
        if (busy_.exchange(true)) {
          RCLCPP_WARN(node_->get_logger(), "Rejecting %s: the arm is busy", name.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        // Before accepting, because a cancel can follow at once
        arm_->clearCancel();
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const Handle<Action> &) {
        arm_->cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, name, work](const Handle<Action> & handle) {
        if (worker_.joinable()) {worker_.join();}
        worker_ = std::thread([this, name, work, handle]() {run<Action>(name, work, handle);});
      });
  }

  template<typename Action>
  void run(const std::string & name, const Work<Action> & work, const Handle<Action> & handle)
  {
    std::shared_ptr<typename Action::Result> result;
    bool reached = false;
    try {
      std::tie(result, reached) = work(handle);
      if (!arm_->clearScene()) {
        RCLCPP_ERROR(node_->get_logger(), "move_group kept obstacles of this station");
      }
    } catch (const std::exception & e) {
      result = std::make_shared<typename Action::Result>();
      result->outcome = Action::Result::NOT_FOLDED;
      result->message = e.what();
      reached = false;
    }
    RCLCPP_INFO(node_->get_logger(), "%s: %s", name.c_str(), result->message.c_str());
    // Before the client hears the result, because it may send the next goal straight away
    busy_ = false;
    try {
      // First, because a cancel can come after the box was picked or placed
      if (reached) {
        handle->succeed(result);
      } else if (handle->is_canceling()) {
        handle->canceled(result);
      } else {
        handle->abort(result);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node_->get_logger(), "%s has no result: %s", name.c_str(), e.what());
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<MoveItArm> arm_;
  std::unique_ptr<PickPlace> pick_place_;
  std::atomic<bool> busy_{false};
  std::thread worker_;
  rclcpp_action::Server<PickBox>::SharedPtr pick_server_;
  rclcpp_action::Server<PlaceBox>::SharedPtr place_server_;
  rclcpp_action::Server<FoldArm>::SharedPtr fold_server_;
};

}  // namespace inspector_manipulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("pick_place_node");
  // Actions, joint states and MoveIt's replies have to come in while a goal is waiting
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  int status = 0;
  try {
    const inspector_manipulation::PickPlaceServer server(node);
    spinner.join();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    status = 1;
    // Also ends a spin that has not started yet, which executor.cancel() would not
    rclcpp::shutdown();
    if (spinner.joinable()) {spinner.join();}
  }
  rclcpp::shutdown();
  return status;
}
