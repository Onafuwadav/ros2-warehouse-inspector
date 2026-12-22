// Pick and place steps: look, approach, grip, check, lift, and the same in reverse

#include "inspector_manipulation/pick_place.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace inspector_manipulation
{

namespace
{

constexpr char kSceneError[] = "the planner did not take the new obstacles";

}  // namespace

PickPlace::PickPlace(PickPlaceConfig config, const ArmKinematics & kinematics, Arm & arm)
: config_(std::move(config)), kinematics_(kinematics), arm_(arm)
{
  if (config_.max_attempts < 1) {
    throw std::invalid_argument("PickPlace: max_attempts must be at least 1");
  }
  if (config_.slot_offsets_m.empty()) {
    throw std::invalid_argument("PickPlace: no slots to place boxes in");
  }
  if (!kinematics_.solve(config_.look) || !kinematics_.solve(config_.tuck)) {
    throw std::invalid_argument("PickPlace: the look or tuck pose is out of reach");
  }
  auto & offsets = config_.slot_offsets_m;
  std::stable_sort(
    offsets.begin(), offsets.end(), [](double a, double b) {return std::abs(a) < std::abs(b);});
  for (const double offset : offsets) {
    if (!kinematics_.solve(graspPose(config_.slot_x_m, offset))) {
      throw std::invalid_argument("PickPlace: a slot is out of reach");
    }
  }
}

bool PickPlace::holding()
{
  // Fingers that hold their position do not follow a box that slips out, so close them again
  if (!closed_ || !arm_.closeGripper()) {
    return false;
  }
  const auto fingers = arm_.fingerPosition();
  return fingers && *fingers > config_.empty_finger_position_m;
}

PickReport PickPlace::pick(const std::string & colour, const Progress & progress)
{
  if (holding()) {
    return {PickOutcome::ALREADY_HOLDING, 0, "there is already a box in the gripper, place_box puts it down"};
  }
  PickReport report;
  bool seen = false;
  for (int attempt = 1; attempt <= config_.max_attempts; ++attempt) {
    report = tryPick(colour, attempt, progress);
    // A look that finds no box is not a grasp
    report.attempts = report.outcome == PickOutcome::NOT_FOUND ? attempt - 1 : attempt;
    if (arm_.canceled() && report.outcome != PickOutcome::PICKED) {
      report.outcome = PickOutcome::CANCELED;
      report.message = "canceled";
      break;
    }
    // Another attempt starts by opening the gripper, which would drop a box it already holds
    if (report.outcome == PickOutcome::PICKED || holding()) {
      break;
    }
    if (report.outcome == PickOutcome::NOT_FOUND) {
      if (seen) {
        report.outcome = PickOutcome::GRASP_FAILED;
        report.message = "the box is no longer in view after a failed grasp";
      }
      break;
    }
    seen = seen || report.outcome == PickOutcome::GRASP_FAILED;
  }
  progress("TUCKING", report.attempts);
  if (report.outcome != PickOutcome::PICKED) {
    // The fingers may have stopped against a box, where no path would count as clear
    // If the planner keeps the boxes the arm may not fold, which is checked next
    static_cast<void>(arm_.setObstacles({}));
  }
  if (!tuck() && report.outcome != PickOutcome::CANCELED) {
    return {PickOutcome::ARM_FAILED, report.attempts, "the arm did not fold for driving"};
  }
  if (report.outcome == PickOutcome::PICKED && !holding()) {
    if (!arm_.setCarrying(false)) {
      return {PickOutcome::ARM_FAILED, report.attempts, kSceneError};
    }
    return {PickOutcome::GRASP_FAILED, report.attempts, "the box fell while the arm folded"};
  }
  return report;
}

PickReport PickPlace::tryPick(
  const std::string & colour, int attempt, const Progress & progress)
{
  const auto arm_failed = [](const std::string & what) {
      return PickReport{PickOutcome::ARM_FAILED, 0, what};
    };

  progress("LOOKING", attempt);
  if (!arm_.setCarrying(false) || !arm_.setObstacles({})) {
    return arm_failed(kSceneError);
  }
  closed_ = false;
  if (!arm_.openGripper()) {
    return arm_failed("the gripper did not open");
  }
  if (!moveTo(config_.look)) {
    return arm_failed("the arm did not reach the look pose");
  }
  const auto boxes = arm_.findBoxes();
  if (!boxes) {
    return arm_failed("no answer from the box detector");
  }
  const auto target = chooseBox(*boxes, colour);
  if (!target) {
    return {PickOutcome::NOT_FOUND, 0, "no " + colour + " box within reach"};
  }

  progress("APPROACHING", attempt);
  const auto grasp = graspPose(target->x, target->y);
  // The box itself is an obstacle until the straight move, which does not look at them
  if (!arm_.setObstacles(*boxes)) {
    return arm_failed(kSceneError);
  }
  if (!moveTo(kinematics_.backedOff(grasp, config_.approach_m)) || !moveStraight(grasp)) {
    return arm_failed("the arm did not reach the box");
  }

  progress("GRASPING", attempt);
  closed_ = true;
  if (!arm_.closeGripper()) {
    return arm_failed("the gripper did not close");
  }
  if (!holding()) {
    // Straight up would also be clear, but backing off keeps the fingers away from other boxes
    closed_ = false;
    if (!arm_.openGripper() ||
      !moveStraight(kinematics_.backedOff(grasp, config_.approach_m)))
    {
      return arm_failed("the arm did not back off after a failed grasp");
    }
    return {PickOutcome::GRASP_FAILED, 0, "the fingers closed on nothing"};
  }

  progress("LIFTING", attempt);
  auto others = *boxes;
  others.erase(
    std::remove_if(
      others.begin(), others.end(),
      [&](const Box & box) {return box.x == target->x && box.y == target->y;}), others.end());
  if (!arm_.setObstacles(others) || !arm_.setCarrying(true)) {
    return arm_failed(kSceneError);
  }
  auto lifted = grasp;
  lifted.z += config_.lift_m;
  if (!moveStraight(lifted)) {
    return arm_failed("the arm did not lift the box");
  }
  if (!holding()) {
    if (!arm_.setCarrying(false)) {
      return arm_failed(kSceneError);
    }
    return {PickOutcome::GRASP_FAILED, 0, "the box slipped out while it was lifted"};
  }
  return {PickOutcome::PICKED, 0, "picked the " + colour + " box"};
}

PlaceReport PickPlace::place(const Progress & progress)
{
  if (!holding()) {
    return {PlaceOutcome::NOT_HOLDING, "there is no box in the gripper"};
  }
  auto report = tryPlace(progress);
  if (arm_.canceled() && report.outcome != PlaceOutcome::PLACED) {
    report = {PlaceOutcome::CANCELED, "canceled"};
  }
  progress("TUCKING", 0);
  if (report.outcome == PlaceOutcome::ARM_FAILED || report.outcome == PlaceOutcome::CANCELED) {
    // Same as after a failed pick
    static_cast<void>(arm_.setObstacles({}));
  }
  if (!tuck() && report.outcome != PlaceOutcome::CANCELED) {
    return {PlaceOutcome::ARM_FAILED, "the arm did not fold for driving"};
  }
  return report;
}

PlaceReport PickPlace::tryPlace(const Progress & progress)
{
  const auto arm_failed = [](const std::string & what) {
      return PlaceReport{PlaceOutcome::ARM_FAILED, what};
    };

  progress("LOOKING", 0);
  if (!arm_.setObstacles({})) {
    return arm_failed(kSceneError);
  }
  if (!moveTo(config_.look)) {
    return arm_failed("the arm did not reach the look pose");
  }
  const auto boxes = arm_.findBoxes();
  if (!boxes) {
    return arm_failed("no answer from the box detector");
  }
  const auto slot = chooseSlot(*boxes);
  if (!slot) {
    return {PlaceOutcome::NO_SPACE, "every slot is taken"};
  }

  progress("LOWERING", 0);
  if (!arm_.setObstacles(*boxes)) {
    return arm_failed(kSceneError);
  }
  auto above = *slot;
  above.z += config_.lift_m;
  if (!moveTo(above)) {
    return arm_failed("the arm did not reach the slot");
  }
  if (!holding()) {
    if (!arm_.setCarrying(false)) {
      return arm_failed(kSceneError);
    }
    return {PlaceOutcome::NOT_HOLDING, "the box fell on the way to the slot"};
  }
  if (!moveStraight(*slot)) {
    return arm_failed("the arm did not lower the box");
  }

  progress("RELEASING", 0);
  if (!arm_.openGripper()) {
    return arm_failed("the gripper did not open");
  }
  closed_ = false;
  if (!arm_.setCarrying(false)) {
    return arm_failed(kSceneError);
  }
  if (!moveStraight(kinematics_.backedOff(*slot, config_.approach_m))) {
    return arm_failed("the arm did not back off from the box");
  }

  progress("CHECKING", 0);
  if (!moveTo(config_.look)) {
    return arm_failed("the arm did not reach the look pose");
  }
  const auto after = arm_.findBoxes();
  if (!after) {
    return arm_failed("no answer from the box detector");
  }
  if (!arm_.setObstacles(*after)) {
    return arm_failed(kSceneError);
  }
  const bool seen = std::any_of(
    after->begin(), after->end(), [&](const Box & box) {
      return std::hypot(box.x - slot->x, box.y - slot->y) < config_.slot_clearance_m / 2.0;
    });
  if (!seen) {
    return {PlaceOutcome::NOT_SEEN, "no box stands in the slot"};
  }
  return {PlaceOutcome::PLACED, "placed the box"};
}

bool PickPlace::moveTo(const GripperPose & pose)
{
  return !arm_.canceled() && arm_.moveTo(pose);
}

bool PickPlace::moveStraight(const GripperPose & pose)
{
  return !arm_.canceled() && arm_.moveStraight(pose);
}

bool PickPlace::tuck()
{
  // Twice, because a cancel can stop the first one
  return arm_.moveTo(config_.tuck) || arm_.moveTo(config_.tuck);
}

GripperPose PickPlace::graspPose(double x, double y) const
{
  return {x, y, config_.surface_z_m + config_.grasp_height_m, 0.0};
}

std::optional<Box> PickPlace::chooseBox(
  const std::vector<Box> & boxes, const std::string & colour) const
{
  std::optional<Box> best;
  for (const auto & box : boxes) {
    const auto grasp = graspPose(box.x, box.y);
    if (box.colour != colour || !kinematics_.solve(grasp) ||
      !kinematics_.solve(kinematics_.backedOff(grasp, config_.approach_m)))
    {
      continue;
    }
    if (!best || std::abs(box.y) < std::abs(best->y)) {
      best = box;
    }
  }
  return best;
}

std::optional<GripperPose> PickPlace::chooseSlot(const std::vector<Box> & boxes) const
{
  for (const double offset : config_.slot_offsets_m) {
    auto slot = graspPose(config_.slot_x_m, offset);
    const bool taken = std::any_of(
      boxes.begin(), boxes.end(), [&](const Box & box) {
        return std::hypot(box.x - slot.x, box.y - slot.y) < config_.slot_clearance_m;
      });
    if (!taken) {
      slot.z += config_.release_gap_m;
      return slot;
    }
  }
  return std::nullopt;
}

}  // namespace inspector_manipulation
