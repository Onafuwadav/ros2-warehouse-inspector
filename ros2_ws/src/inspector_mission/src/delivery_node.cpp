// ROS 2 wrapper around DeliveryLogic

// Serves: move_box
// Calls:  dock_robot, undock_robot, fold_arm, pick_box, place_box
// Subscribes: detections
// Publishes: detected_dock_pose (map pose of the marker being docked at), run_events

// All runs on a single-threaded executor, so callbacks never run at the same time

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "inspector_interfaces/action/fold_arm.hpp"
#include "inspector_interfaces/action/move_box.hpp"
#include "inspector_interfaces/action/pick_box.hpp"
#include "inspector_interfaces/action/place_box.hpp"
#include "inspector_interfaces/msg/marker_detection_array.hpp"
#include "inspector_interfaces/msg/run_event.hpp"
#include "inspector_mission/delivery_logic.hpp"
#include "nav2_msgs/action/dock_robot.hpp"
#include "nav2_msgs/action/undock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace inspector_mission
{

using inspector_interfaces::action::FoldArm;
using inspector_interfaces::action::MoveBox;
using inspector_interfaces::action::PickBox;
using inspector_interfaces::action::PlaceBox;
using inspector_interfaces::msg::MarkerDetectionArray;
using inspector_interfaces::msg::RunEvent;
using nav2_msgs::action::DockRobot;
using nav2_msgs::action::UndockRobot;
using MoveBoxHandle = rclcpp_action::ServerGoalHandle<MoveBox>;

// The outcome is cast from one to the other
static_assert(static_cast<int>(DeliveryOutcome::DELIVERED) == MoveBox::Result::DELIVERED);
static_assert(static_cast<int>(DeliveryOutcome::NOT_FOUND) == MoveBox::Result::NOT_FOUND);
static_assert(static_cast<int>(DeliveryOutcome::PICK_FAILED) == MoveBox::Result::PICK_FAILED);
static_assert(static_cast<int>(DeliveryOutcome::RETURNED) == MoveBox::Result::RETURNED);
static_assert(static_cast<int>(DeliveryOutcome::PLACE_FAILED) == MoveBox::Result::PLACE_FAILED);
static_assert(static_cast<int>(DeliveryOutcome::DOCK_FAILED) == MoveBox::Result::DOCK_FAILED);
static_assert(static_cast<int>(DeliveryOutcome::CANCELED) == MoveBox::Result::CANCELED);
static_assert(static_cast<int>(DeliveryOutcome::ARM_FAILED) == MoveBox::Result::ARM_FAILED);

class DeliveryNode : public rclcpp::Node
{
public:
  DeliveryNode()
  : Node("delivery_node")
  {
    stations_ = loadStations(declare_parameter<std::string>("docks_file"));
    colours_ = declare_parameter<std::vector<std::string>>("colours");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    event_pub_ = create_publisher<RunEvent>("/run_events", 10);
    dock_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("detected_dock_pose", 1);
    detections_sub_ = create_subscription<MarkerDetectionArray>(
      "/detections", 10,
      [this](MarkerDetectionArray::ConstSharedPtr msg) {publishDockPose(*msg);});

    dock_client_ = rclcpp_action::create_client<DockRobot>(this, "dock_robot");
    undock_client_ = rclcpp_action::create_client<UndockRobot>(this, "undock_robot");
    fold_client_ = rclcpp_action::create_client<FoldArm>(this, "fold_arm");
    pick_client_ = rclcpp_action::create_client<PickBox>(this, "pick_box");
    place_client_ = rclcpp_action::create_client<PlaceBox>(this, "place_box");

    action_server_ = rclcpp_action::create_server<MoveBox>(
      this, "move_box",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveBox::Goal> goal) {
        return onGoalRequest(*goal);
      },
      [this](std::shared_ptr<MoveBoxHandle>) {
        cancel_requested_ = true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<MoveBoxHandle> handle) {onGoalAccepted(handle);});

    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {onTimer();});
    RCLCPP_INFO(get_logger(), "Ready to move boxes between %zu stations", stations_.size());
  }

private:
  // Stations to look at: the ones asked for, or else every shelf but the destination
  std::vector<std::string> sourcesOf(const MoveBox::Goal & goal) const
  {
    if (!goal.sources.empty()) {
      return goal.sources;
    }
    auto shelves = shelvesOf(stations_);
    shelves.erase(
      std::remove(shelves.begin(), shelves.end(), goal.destination), shelves.end());
    return shelves;
  }

  rclcpp_action::GoalResponse onGoalRequest(const MoveBox::Goal & goal)
  {
    const auto reject = [this](const std::string & why) {
        RCLCPP_WARN(get_logger(), "Rejecting goal: %s", why.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      };
    if (active_goal_) {
      return reject("a delivery is already running");
    }
    if (std::find(colours_.begin(), colours_.end(), goal.colour) == colours_.end()) {
      return reject("no boxes are '" + goal.colour + "'");
    }
    auto named = sourcesOf(goal);
    if (named.empty()) {
      return reject("there is no shelf to look at");
    }
    named.push_back(goal.destination);
    for (const auto & station : named) {
      if (!stations_.count(station)) {
        return reject("unknown station '" + station + "'");
      }
    }
    if (std::count(named.begin(), named.end(), goal.destination) > 1) {
      return reject("'" + goal.destination + "' is both a source and the destination");
    }
    if (!dock_client_->action_server_is_ready() || !undock_client_->action_server_is_ready()) {
      return reject("Nav2's docking server is not available");
    }
    if (!fold_client_->action_server_is_ready() || !pick_client_->action_server_is_ready() ||
      !place_client_->action_server_is_ready())
    {
      return reject("the pick and place node is not available");
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void onGoalAccepted(std::shared_ptr<MoveBoxHandle> handle)
  {
    active_goal_ = handle;
    cancel_requested_ = false;
    started_at_s_ = now().seconds();
    const auto goal = handle->get_goal();
    event(
      RunEvent::INFO, "DELIVERY_STARTED", goal->colour + " box to " + goal->destination);
    apply(logic_.start(sourcesOf(*goal), goal->destination));
  }

  // Next step from the logic -> action goal, or the result of the whole delivery
  void apply(const DeliveryCommand & command)
  {
    publishFeedback();
    switch (command.step) {
      case DeliveryStep::FOLD: {
          send<FoldArm>(
            fold_client_, FoldArm::Goal(), [this](bool ok, const FoldArm::Result & result) {
              return logic_.onFolded(ok, messageOf(result.message));
            });
          break;
        }
      case DeliveryStep::DOCK: {
          DockRobot::Goal goal;
          goal.dock_id = command.station;
          send<DockRobot>(
            dock_client_, goal, [this](bool ok, const DockRobot::Result & result) {
              if (!ok) {
                event(
                  RunEvent::WARN, "DOCK_FAILED",
                  logic_.station() + ", Nav2 error " + std::to_string(result.error_code));
              }
              return logic_.onDocked(ok);
            });
          break;
        }
      case DeliveryStep::PICK: {
          PickBox::Goal goal;
          goal.colour = active_goal_->get_goal()->colour;
          send<PickBox>(
            pick_client_, goal, [this](bool ok, const PickBox::Result & result) {
              auto end = PickEnd::FAILED;
              if (ok) {
                end = PickEnd::PICKED;
              } else if (result.outcome == PickBox::Result::NOT_FOUND) {
                end = PickEnd::NOT_FOUND;
              } else if (isStretchedOut(result)) {
                end = PickEnd::NOT_FOLDED;
              }
              const auto message = messageOf(result.message);
              event(
                ok ? RunEvent::INFO : RunEvent::WARN, ok ? "BOX_PICKED" : "BOX_NOT_PICKED",
                logic_.station() + ": " + message);
              return logic_.onPicked(end, static_cast<int>(result.attempts), message);
            });
          break;
        }
      case DeliveryStep::PLACE: {
          send<PlaceBox>(
            place_client_, PlaceBox::Goal(), [this](bool ok, const PlaceBox::Result & result) {
              auto end = PlaceEnd::FAILED;
              if (ok) {
                end = PlaceEnd::PLACED;
              } else if (result.outcome == PlaceBox::Result::NO_SPACE) {
                end = PlaceEnd::NO_SPACE;
              } else if (isStretchedOut(result)) {
                end = PlaceEnd::NOT_FOLDED;
              }
              const auto message = messageOf(result.message);
              event(
                ok ? RunEvent::INFO : RunEvent::WARN, ok ? "BOX_PLACED" : "BOX_NOT_PLACED",
                logic_.station() + ": " + message);
              return logic_.onPlaced(end, message);
            });
          break;
        }
      case DeliveryStep::UNDOCK: {
          send<UndockRobot>(
            undock_client_, UndockRobot::Goal(), [this](bool ok, const UndockRobot::Result &) {
              if (!ok) {
                event(RunEvent::WARN, "UNDOCK_FAILED", logic_.station());
              }
              return logic_.onUndocked();
            });
          break;
        }
      case DeliveryStep::FINISH:
        finishDelivery();
        break;
    }
  }

  // Result of a failed pick or place -> whether the arm has to count as stretched out
  // Without a message there was no result, and nobody knows how far the arm got
  template<typename Result>
  static bool isStretchedOut(const Result & result)
  {
    return result.outcome == Result::NOT_FOLDED || result.message.empty();
  }

  // Message of the arm -> the same, or why there is none
  static std::string messageOf(const std::string & message)
  {
    return message.empty() ? "the arm did not take the order, or stopped answering" : message;
  }

  // Sends a goal and applies what next returns once it ended; ok is false unless it succeeded
  // A refused goal and a server that went away count as failed, with an empty result
  template<typename Action>
  void send(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename Action::Goal & goal,
    std::function<DeliveryCommand(bool, const typename Action::Result &)> next)
  {
    // A reply that comes after its step was given up must not count for the next step
    const auto step = ++step_id_;
    const auto end = [this, step, next](bool ok, const typename Action::Result & result) {
        if (step != step_id_) {return;}
        ++step_id_;
        cancel_step_ = nullptr;
        check_step_ = nullptr;
        apply(next(ok, result));
      };
    step_refused_ = false;
    check_step_ = [this, client, end]() {
        if (!step_refused_ && client->action_server_is_ready()) {
          return;
        }
        RCLCPP_ERROR(
          get_logger(), step_refused_ ?
          "An action server refused a step" : "An action server stopped during the delivery");
        // It may only have been out of sight for a moment, and must not go on beside the next step
        if (cancel_step_) {
          cancel_step_();
        }
        end(false, typename Action::Result());
      };

    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback =
      [this, client, step](
      typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr handle) {
        if (step != step_id_) {
          if (handle) {client->async_cancel_goal(handle);}
          return;
        }
        if (!handle) {
          // Left to the timer, since sending the next goal from here locks up the client
          step_refused_ = true;
          return;
        }
        cancel_step_ = [client, handle]() {client->async_cancel_goal(handle);};
      };
    options.result_callback =
      [end](const typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult & result) {
        end(
          result.code == rclcpp_action::ResultCode::SUCCEEDED,
          result.result ? *result.result : typename Action::Result());
      };
    client->async_send_goal(goal, options);
  }

  void onTimer()
  {
    if (!active_goal_) {
      return;
    }
    if (cancel_requested_) {
      logic_.cancel();
      // The running step may have no handle to cancel yet, and still has to end after it did
      if (const auto cancel_step = std::exchange(cancel_step_, nullptr)) {
        cancel_step();
      }
    }
    // Copied, because giving up on the step replaces it
    if (const auto check_step = check_step_) {
      check_step();
    }
    publishFeedback();
  }

  void finishDelivery()
  {
    auto result = std::make_shared<MoveBox::Result>();
    result->outcome = static_cast<std::uint8_t>(logic_.outcome());
    result->message = logic_.message();
    result->colour = active_goal_->get_goal()->colour;
    result->destination = active_goal_->get_goal()->destination;
    result->source = logic_.pickedFrom();
    result->pick_attempts = static_cast<std::uint32_t>(logic_.pickAttempts());
    result->duration_s = now().seconds() - started_at_s_;

    const bool delivered = logic_.outcome() == DeliveryOutcome::DELIVERED;
    event(
      delivered ? RunEvent::INFO : RunEvent::WARN,
      delivered ? "DELIVERY_DONE" : "DELIVERY_FAILED", result->message);
    if (delivered) {
      active_goal_->succeed(result);
    } else if (active_goal_->is_canceling()) {
      active_goal_->canceled(result);
    } else {
      active_goal_->abort(result);
    }
    active_goal_.reset();
  }

  void publishFeedback()
  {
    if (!active_goal_) {
      return;
    }
    auto feedback = std::make_shared<MoveBox::Feedback>();
    feedback->state = toString(logic_.state());
    feedback->station = logic_.station();
    active_goal_->publish_feedback(feedback);
  }

  // Marker of the station the robot is docking at -> pose Nav2's docking server steers by
  // The heading is the map's, because one read from a marker seen head-on scatters by degrees
  void publishDockPose(const MarkerDetectionArray & msg)
  {
    if (!active_goal_ || (logic_.state() != DeliveryState::TO_SOURCE &&
      logic_.state() != DeliveryState::TO_DESTINATION))
    {
      return;
    }
    const auto & station = stations_.at(logic_.station());
    for (const auto & marker : msg.detections) {
      // Also false for NaN, which the docking server would pass on to the wheels
      const bool has_pose = marker.distance_m > 0.0F;
      if (marker.marker_id != station.marker_id || !has_pose) {
        continue;
      }
      geometry_msgs::msg::PoseStamped in_camera;
      in_camera.header = msg.header;
      in_camera.pose = marker.pose;
      try {
        auto in_map = tf_buffer_->transform(in_camera, "map", tf2::durationFromSec(0.05));
        tf2::Quaternion heading;
        heading.setRPY(0.0, 0.0, station.heading_rad);
        in_map.pose.orientation = tf2::toMsg(heading);
        dock_pose_pub_->publish(in_map);
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Marker has no place in the map: %s", e.what());
      }
    }
  }

  void event(std::uint8_t severity, const std::string & code, const std::string & text)
  {
    if (severity == RunEvent::INFO) {
      RCLCPP_INFO(get_logger(), "%s: %s", code.c_str(), text.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s: %s", code.c_str(), text.c_str());
    }
    RunEvent msg;
    msg.header.stamp = now();
    msg.severity = severity;
    msg.source = get_name();
    msg.code = code;
    msg.message = text;
    event_pub_->publish(msg);
  }

  DeliveryLogic logic_;
  Stations stations_;
  std::vector<std::string> colours_;
  std::shared_ptr<MoveBoxHandle> active_goal_;
  double started_at_s_{0.0};
  bool cancel_requested_{false};
  std::uint64_t step_id_{0};
  std::function<void()> cancel_step_;
  // Ends the running step if its server refused it or went away
  std::function<void()> check_step_;
  bool step_refused_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Server<MoveBox>::SharedPtr action_server_;
  rclcpp_action::Client<DockRobot>::SharedPtr dock_client_;
  rclcpp_action::Client<UndockRobot>::SharedPtr undock_client_;
  rclcpp_action::Client<FoldArm>::SharedPtr fold_client_;
  rclcpp_action::Client<PickBox>::SharedPtr pick_client_;
  rclcpp_action::Client<PlaceBox>::SharedPtr place_client_;
  rclcpp::Publisher<RunEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr dock_pose_pub_;
  rclcpp::Subscription<MarkerDetectionArray>::SharedPtr detections_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace inspector_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<inspector_mission::DeliveryNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("delivery_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
