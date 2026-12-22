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
constexpr char kGripperError[] = "the gripper does not answer";
constexpr char kOpenError[] = "the gripper did not open";
constexpr char kStuckError[] = "the arm did not back out from between the boxes";
constexpr char kTuckError[] = "the arm did not fold for driving";
constexpr char kMayHold[] = ", it may hold a box";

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
    if (!reachable(slotPose(offset))) {
      throw std::invalid_argument("PickPlace: a slot is out of reach");
    }
  }
}

std::optional<bool> PickPlace::holding()
{
  if (!closed_) {
    return false;
  }
  // Fingers that hold their position do not follow a box that slips out, so close them again
  const auto fingers = arm_.closeGripper() ? arm_.fingerPosition() : std::nullopt;
  if (!fingers) {
    return std::nullopt;
  }
  return *fingers > config_.empty_finger_position_m;
}

bool PickPlace::open()
{
  // Still counts as closed after a failure, because it may not have let go
  closed_ = !arm_.openGripper();
  return !closed_;
}

bool PickPlace::fold()
{
  // An earlier run may have left a box in the gripper
  if (!arm_.setCarrying(holding().value_or(true)) || !arm_.setObstacles({})) {
    return false;
  }
  // The boxes around the gripper are not known here, so there is no way around them
  return backOut() && tuck();
}

PickReport PickPlace::pick(const std::string & colour, const Progress & progress)
{
  const auto held = holding();
  if (!held) {
    return {PickOutcome::ARM_FAILED, 0, kGripperError};
  }
  if (*held) {
    return {
      PickOutcome::ALREADY_HOLDING, 0,
      "there is already a box in the gripper, place_box puts it down"};
  }
  PickReport report;
  int grasps = 0;
  int attempt = 0;
  while (attempt < config_.max_attempts) {
    ++attempt;
    report = tryPick(colour, attempt, progress);
    grasps += report.attempts;
    // Another attempt starts by opening the gripper, which would drop a box it already holds
    if (arm_.canceled() || report.outcome == PickOutcome::PICKED || holding().value_or(true)) {
      break;
    }
    if (report.outcome == PickOutcome::NOT_FOUND) {
      if (grasps > 0) {
        report.outcome = PickOutcome::GRASP_FAILED;
        report.message = "the box is no longer in view after a failed grasp";
      }
      break;
    }
  }
  report.attempts = grasps;

  progress("TUCKING", attempt);
  const bool tucked = tuck();
  const auto kept = holding();
  if (!tucked) {
    return {
      PickOutcome::NOT_FOLDED, grasps,
      std::string(kTuckError) + (kept.value_or(true) ? kMayHold : "")};
  }
  if (!kept) {
    return {PickOutcome::ARM_FAILED, grasps, std::string(kGripperError) + kMayHold};
  }
  if (*kept) {
    return {PickOutcome::PICKED, grasps, "picked the " + colour + " box"};
  }
  if (report.outcome == PickOutcome::PICKED) {
    if (!arm_.setCarrying(false)) {
      return {PickOutcome::ARM_FAILED, grasps, kSceneError};
    }
    return {PickOutcome::GRASP_FAILED, grasps, "the box fell while the arm folded"};
  }
  if (arm_.canceled()) {
    return {PickOutcome::CANCELED, grasps, "canceled"};
  }
  return report;
}

PickReport PickPlace::tryPick(
  const std::string & colour, int attempt, const Progress & progress)
{
  int grasps = 0;
  const auto arm_failed = [&grasps](const std::string & what) {
      return PickReport{PickOutcome::ARM_FAILED, grasps, what};
    };

  progress("LOOKING", attempt);
  if (!backOut()) {
    return arm_failed(kStuckError);
  }
  if (!arm_.setCarrying(false) || !arm_.setObstacles({})) {
    return arm_failed(kSceneError);
  }
  if (!open()) {
    return arm_failed(kOpenError);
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
  const auto before = kinematics_.backedOff(grasp, config_.approach_m);
  // The box itself is an obstacle until the straight move, which does not look at them
  if (!arm_.setObstacles(*boxes)) {
    return arm_failed(kSceneError);
  }
  if (!moveTo(before)) {
    return arm_failed("the arm did not get near the box");
  }
  way_out_ = before;
  if (!moveStraight(grasp)) {
    return arm_failed("the arm did not reach the box");
  }

  progress("GRASPING", attempt);
  grasps = 1;
  closed_ = true;
  const auto gripped = holding();
  if (!gripped) {
    return arm_failed(kGripperError);
  }
  if (!*gripped) {
    // Straight up would also be clear, but backing off keeps the fingers away from other boxes
    if (!open()) {
      return arm_failed(kOpenError);
    }
    if (!moveStraight(before)) {
      return arm_failed("the arm did not back off after a failed grasp");
    }
    way_out_.reset();
    return {PickOutcome::GRASP_FAILED, grasps, "the fingers closed on nothing"};
  }

  progress("LIFTING", attempt);
  const auto lifted = raised(grasp);
  way_out_ = lifted;
  auto others = *boxes;
  others.erase(
    std::remove_if(
      others.begin(), others.end(),
      [&](const Box & box) {return box.x == target->x && box.y == target->y;}), others.end());
  if (!arm_.setObstacles(others) || !arm_.setCarrying(true)) {
    return arm_failed(kSceneError);
  }
  if (!moveStraight(lifted)) {
    return arm_failed("the arm did not lift the box");
  }
  way_out_.reset();
  const auto lifted_box = holding();
  if (!lifted_box) {
    return arm_failed(kGripperError);
  }
  if (!*lifted_box) {
    if (!arm_.setCarrying(false)) {
      return arm_failed(kSceneError);
    }
    return {PickOutcome::GRASP_FAILED, grasps, "the box slipped out while it was lifted"};
  }
  return {PickOutcome::PICKED, grasps, ""};
}

PlaceReport PickPlace::place(const Progress & progress)
{
  const auto held = holding();
  if (!held) {
    return {PlaceOutcome::ARM_FAILED, kGripperError};
  }
  if (!*held) {
    return {PlaceOutcome::NOT_HOLDING, "there is no box in the gripper"};
  }
  auto report = tryPlace(progress);
  // Also closes again on a box that a failed opening left loose
  const auto kept = holding();
  if (arm_.canceled() && report.outcome != PlaceOutcome::PLACED) {
    report.outcome = PlaceOutcome::CANCELED;
    if (!kept) {
      report.message = "canceled, the box may still be in the gripper";
    } else if (*kept) {
      report.message = "canceled with the box still in the gripper";
    } else {
      report.message = closed_ ? "canceled, and the box fell" :
        "canceled after letting go of the box";
    }
  }
  progress("TUCKING", 0);
  if (!tuck()) {
    return {PlaceOutcome::NOT_FOLDED, report.message + ", and " + kTuckError};
  }
  return report;
}

PlaceReport PickPlace::tryPlace(const Progress & progress)
{
  const auto arm_failed = [](const std::string & what) {
      return PlaceReport{PlaceOutcome::ARM_FAILED, what};
    };

  progress("LOOKING", 0);
  if (!backOut()) {
    return arm_failed(kStuckError);
  }
  // An earlier run may have picked the box, so the planner might not know of it
  if (!arm_.setObstacles({}) || !arm_.setCarrying(true)) {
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
  const auto above = raised(*slot);
  if (!moveTo(above)) {
    return arm_failed("the arm did not reach the slot");
  }
  const auto held = holding();
  if (!held) {
    return arm_failed(kGripperError);
  }
  if (!*held) {
    if (!arm_.setCarrying(false)) {
      return arm_failed(kSceneError);
    }
    return {PlaceOutcome::NOT_HOLDING, "the box fell on the way to the slot"};
  }
  way_out_ = above;
  if (!moveStraight(*slot)) {
    return arm_failed("the arm did not lower the box");
  }

  progress("RELEASING", 0);
  if (!open()) {
    return arm_failed(kOpenError);
  }
  // Straight up with open fingers could lift the box again
  way_out_ = kinematics_.backedOff(*slot, config_.approach_m);
  if (!arm_.setCarrying(false)) {
    return arm_failed(kSceneError);
  }
  if (!moveStraight(*way_out_)) {
    return arm_failed("the arm did not back off from the box");
  }
  way_out_.reset();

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
  return arm_.moveTo(pose, false);
}

bool PickPlace::moveStraight(const GripperPose & pose)
{
  return arm_.moveStraight(pose, false);
}

bool PickPlace::tuck()
{
  const bool out = backOut();
  // Twice, because a cancel can stop the first one
  bool tucked = arm_.moveTo(config_.tuck, true) || arm_.moveTo(config_.tuck, true);
  if (!tucked && out) {
    // Too close to a box to count as clear of it, so plan as if there were none
    tucked = arm_.setObstacles({}) && arm_.moveTo(config_.tuck, true);
  }
  if (tucked) {
    way_out_.reset();
  }
  return tucked;
}

bool PickPlace::backOut()
{
  // Twice for the same reason as in tuck
  if (way_out_ && !arm_.moveStraight(*way_out_, true) && !arm_.moveStraight(*way_out_, true)) {
    return false;
  }
  way_out_.reset();
  return true;
}

GripperPose PickPlace::graspPose(double x, double y) const
{
  return {x, y, config_.surface_z_m + config_.grasp_height_m, 0.0};
}

GripperPose PickPlace::slotPose(double offset_m) const
{
  auto pose = graspPose(config_.slot_x_m, offset_m);
  pose.z += config_.release_gap_m;
  return pose;
}

GripperPose PickPlace::raised(const GripperPose & pose) const
{
  auto up = kinematics_.backedOff(pose, config_.lift_back_m);
  up.z += config_.lift_m;
  return up;
}

bool PickPlace::reachable(const GripperPose & pose) const
{
  return kinematics_.solve(pose) && kinematics_.solve(raised(pose)) &&
         kinematics_.solve(kinematics_.backedOff(pose, config_.approach_m));
}

std::optional<Box> PickPlace::chooseBox(
  const std::vector<Box> & boxes, const std::string & colour) const
{
  std::optional<Box> best;
  for (const auto & box : boxes) {
    if (box.colour != colour || !reachable(graspPose(box.x, box.y))) {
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
    const auto slot = slotPose(offset);
    const bool taken = std::any_of(
      boxes.begin(), boxes.end(), [&](const Box & box) {
        return std::hypot(box.x - slot.x, box.y - slot.y) < config_.slot_clearance_m;
      });
    if (!taken) {
      return slot;
    }
  }
  return std::nullopt;
}

}  // namespace inspector_manipulation
