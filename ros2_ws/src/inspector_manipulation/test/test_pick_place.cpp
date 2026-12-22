// Unit tests for PickPlace with a scripted arm in place of MoveIt and Gazebo

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "inspector_manipulation/arm_kinematics.hpp"
#include "inspector_manipulation/pick_place.hpp"

using inspector_manipulation::Arm;
using inspector_manipulation::ArmKinematics;
using inspector_manipulation::Box;
using inspector_manipulation::GripperPose;
using inspector_manipulation::PickOutcome;
using inspector_manipulation::PickPlace;
using inspector_manipulation::PickPlaceConfig;
using inspector_manipulation::PlaceOutcome;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kGraspZ = 0.445;

ArmKinematics kinematics()
{
  return ArmKinematics(
    {0.072, 0.0, 0.36, 0.024, 0.128, 0.124, 0.126},
    {{-kPi, -1.5, -1.5, -1.7}, {kPi, 1.5, 1.4, 1.97}});
}

PickPlaceConfig config()
{
  PickPlaceConfig c;
  c.look = {0.22, 0.0, 0.52, 0.6};
  c.tuck = {0.20, 0.0, 0.50, 0.0};
  c.slot_offsets_m = {-0.12, 0.0, 0.12};
  return c;
}

// A shelf and a gripper: closing within 1.5 cm of a box grips it, opening puts it down
class FakeArm : public Arm
{
public:
  std::vector<Box> shelf;
  std::optional<Box> held;
  bool open = true;
  GripperPose at;
  std::vector<GripperPose> moves;
  std::vector<Box> obstacles;
  // Changes to the planning scene so far
  int scenes = 0;
  bool carrying = false;

  // Faults: grasps left that miss, call number at which something breaks (0 = never)
  int misses = 0;
  int fail_move = 0;
  int slip_at_move = 0;
  int cancel_at_move = 0;
  int cancel_after_move = 0;
  int gripper_dies_at_move = 0;
  int refuse_scene = 0;
  int throw_at_move = 0;
  // Openings of the gripper still to fail
  int refuse_open = 0;
  // Every move from this one on fails (0 = never)
  int dead_from_move = 0;
  bool detector_works = true;
  bool gripper_works = true;
  // No path to the fold is free of the boxes on the shelf
  bool boxes_in_the_way = false;
  // Boxes put down vanish, as if they rolled off the shelf
  bool lose_placed = false;

  bool moveTo(const GripperPose & pose, bool even_canceled) override
  {
    const bool blocked = boxes_in_the_way && !obstacles.empty() && pose.x == config().tuck.x;
    return !blocked && move(pose, even_canceled);
  }

  bool moveStraight(const GripperPose & pose, bool even_canceled) override
  {
    return move(pose, even_canceled);
  }

  bool openGripper() override
  {
    if (!gripper_works || refuse_open-- > 0) {return false;}
    open = true;
    if (held) {
      held->x = at.x;
      held->y = at.y;
      if (!lose_placed) {shelf.push_back(*held);}
      held.reset();
    }
    return true;
  }

  bool closeGripper() override
  {
    if (!gripper_works) {return false;}
    if (!open) {return true;}
    open = false;
    const auto near = std::find_if(
      shelf.begin(), shelf.end(), [&](const Box & box) {
        return std::hypot(box.x - at.x, box.y - at.y) < 0.015 && std::abs(at.z - kGraspZ) < 0.01;
      });
    if (near != shelf.end() && misses-- <= 0) {
      held = *near;
      shelf.erase(near);
    }
    return true;
  }

  std::optional<double> fingerPosition() override
  {
    return open ? 0.019 : (held ? -0.001 : -0.010);
  }

  std::optional<std::vector<Box>> findBoxes() override
  {
    return detector_works ? std::optional(shelf) : std::nullopt;
  }

  bool setObstacles(const std::vector<Box> & boxes) override
  {
    obstacles = boxes;
    return ++scenes != refuse_scene;
  }

  bool setCarrying(bool now) override
  {
    carrying = now;
    return ++scenes != refuse_scene;
  }

  bool canceled() const override {return canceled_;}

private:
  bool move(const GripperPose & pose, bool even_canceled)
  {
    if (canceled_ && !even_canceled) {return false;}
    moves.push_back(pose);
    const int count = static_cast<int>(moves.size());
    if (count == throw_at_move) {throw std::runtime_error("lost the controller");}
    if (count == gripper_dies_at_move) {gripper_works = false;}
    if (count == slip_at_move) {held.reset();}
    if (count == cancel_at_move) {
      canceled_ = true;
      return false;
    }
    if (count == fail_move || (dead_from_move > 0 && count >= dead_from_move)) {return false;}
    at = pose;
    if (count == cancel_after_move) {canceled_ = true;}
    return true;
  }

  bool canceled_ = false;
};

Box red(double x = 0.37, double y = 0.0) {return {"red", x, y, 0.435};}
Box green(double x = 0.37, double y = 0.12) {return {"green", x, y, 0.435};}

const auto kQuiet = [](const std::string &, int) {};

void expectAt(const GripperPose & pose, const GripperPose & expected)
{
  EXPECT_NEAR(pose.x, expected.x, 1e-9);
  EXPECT_NEAR(pose.y, expected.y, 1e-9);
  EXPECT_NEAR(pose.z, expected.z, 1e-9);
}

}  // namespace

TEST(Pick, TakesTheBoxOfTheAskedColour)
{
  FakeArm arm;
  arm.shelf = {green(), red()};
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::PICKED);
  EXPECT_EQ(report.attempts, 1);
  ASSERT_TRUE(arm.held);
  EXPECT_EQ(arm.held->colour, "red");
  EXPECT_TRUE(arm.carrying);
  // Only the box left behind is in the way on the drive back to the tuck pose
  ASSERT_EQ(arm.obstacles.size(), 1U);
  EXPECT_EQ(arm.obstacles[0].colour, "green");
  // Look, 8 cm short of the box, at the box, 5 cm up and 2 cm back, tuck
  ASSERT_EQ(arm.moves.size(), 5U);
  expectAt(arm.moves[1], {0.29, 0.0, kGraspZ, 0.0});
  expectAt(arm.moves[2], {0.37, 0.0, kGraspZ, 0.0});
  expectAt(arm.moves[3], {0.35, 0.0, 0.495, 0.0});
  expectAt(arm.moves[4], {0.20, 0.0, 0.50, 0.0});
}

TEST(Pick, PrefersTheBoxNearestTheMiddle)
{
  FakeArm arm;
  arm.shelf = {red(0.37, -0.12), red(0.36, 0.02), red(0.37, 0.12)};
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  EXPECT_DOUBLE_EQ(arm.held->y, 0.02);
}

TEST(Pick, TriesAgainAfterAMissedGrasp)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.misses = 2;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::PICKED);
  EXPECT_EQ(report.attempts, 3);
}

TEST(Pick, GivesUpAfterTheLastAttempt)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.misses = 3;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::GRASP_FAILED);
  EXPECT_EQ(report.attempts, 3);
  EXPECT_FALSE(arm.carrying);
  expectAt(arm.at, config().tuck);
}

TEST(Pick, NoBoxOfThatColourIsNotRetried)
{
  FakeArm arm;
  arm.shelf = {green()};
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::NOT_FOUND);
  EXPECT_EQ(report.attempts, 0);
  expectAt(arm.at, config().tuck);
}

TEST(Pick, ReachesBoxesAtTheFrontUpTo24CmToTheSide)
{
  const auto outcome = [](double y) {
      FakeArm arm;
      arm.shelf = {red(0.34, y)};
      return PickPlace(config(), kinematics(), arm).pick("red", kQuiet).outcome;
    };
  for (const int side : {-1, 1}) {
    EXPECT_EQ(outcome(side * 0.24), PickOutcome::PICKED);
    EXPECT_EQ(outcome(side * 0.25), PickOutcome::NOT_FOUND);
  }
}

TEST(Pick, BoxOutOfReachCountsAsNotFound)
{
  FakeArm arm;
  arm.shelf = {red(0.55, 0.0)};
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::NOT_FOUND);
}

TEST(Pick, BoxThatCannotBeLiftedCountsAsNotFound)
{
  // The gripper gets to the box, but not 5 cm higher
  auto straight_up = config();
  straight_up.lift_back_m = 0.0;
  const Box far = red(0.42);
  ASSERT_TRUE(kinematics().solve({far.x, far.y, kGraspZ, 0.0}));
  FakeArm arm;
  arm.shelf = {far};
  PickPlace robot(straight_up, kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::NOT_FOUND);
  EXPECT_EQ(arm.shelf.size(), 1U);
}

TEST(Pick, BoxLostWhileLiftingIsNotReportedAsPicked)
{
  FakeArm arm;
  arm.shelf = {red()};
  // Fourth move is the lift; the box is gone from the shelf, so the next look finds nothing
  arm.slip_at_move = 4;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::GRASP_FAILED);
  EXPECT_EQ(report.attempts, 1);
  EXPECT_FALSE(arm.carrying);
}

TEST(Pick, BoxLostWhileFoldingIsNotReportedAsPicked)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.slip_at_move = 5;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::GRASP_FAILED);
  EXPECT_FALSE(arm.carrying);
}

TEST(Pick, FailedMoveIsRetried)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.fail_move = 2;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::PICKED);
  // The first try never got to closing the gripper
  EXPECT_EQ(report.attempts, 1);
}

TEST(Pick, LeavesTheWayItCameAfterAFailureAtTheBox)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.fail_move = 3;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  // Straight back out first, and only then to the look pose for another try
  ASSERT_GT(arm.moves.size(), 5U);
  expectAt(arm.moves[3], {0.29, 0.0, kGraspZ, 0.0});
  expectAt(arm.moves[4], config().look);
}

TEST(Pick, CancelAtTheBoxBacksOutBeforeFolding)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.cancel_at_move = 3;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::CANCELED);
  ASSERT_EQ(arm.moves.size(), 5U);
  expectAt(arm.moves[3], {0.29, 0.0, kGraspZ, 0.0});
  expectAt(arm.moves[4], config().tuck);
}

TEST(Pick, CancelWithTheBoxInTheGripperReportsIt)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.cancel_at_move = 4;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  EXPECT_TRUE(arm.held);
  // The lift is finished before the arm folds
  ASSERT_EQ(arm.moves.size(), 6U);
  expectAt(arm.moves[4], {0.35, 0.0, 0.495, 0.0});
}

TEST(Pick, ReportsAnArmThatDoesNotFold)
{
  FakeArm empty;
  empty.shelf = {green()};
  empty.dead_from_move = 2;
  PickPlace robot(config(), kinematics(), empty);
  auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::NOT_FOLDED);
  EXPECT_EQ(report.message.find("hold a box"), std::string::npos);

  FakeArm full;
  full.shelf = {red()};
  full.dead_from_move = 5;
  PickPlace other(config(), kinematics(), full);
  report = other.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::NOT_FOLDED);
  EXPECT_NE(report.message.find("hold a box"), std::string::npos);
  EXPECT_TRUE(full.held);
}

TEST(Pick, FoldsAtTheSecondTry)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.fail_move = 5;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  EXPECT_EQ(arm.moves.size(), 6U);
  expectAt(arm.at, config().tuck);
}

TEST(Pick, FoldsPastBoxesThatThePlannerCannotAvoid)
{
  FakeArm arm;
  arm.shelf = {red(), green()};
  arm.boxes_in_the_way = true;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  EXPECT_TRUE(arm.obstacles.empty());
  expectAt(arm.at, config().tuck);
}

TEST(Pick, TriesAgainAfterTheGripperDidNotOpen)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.refuse_open = 1;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);

  // Never opens, and says so
  FakeArm shut;
  shut.shelf = {red()};
  shut.refuse_open = 3;
  PickPlace other(config(), kinematics(), shut);
  const auto report = other.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::ARM_FAILED);
  EXPECT_NE(report.message.find("did not open"), std::string::npos);
}

TEST(Fold, FoldsFromAnywhere)
{
  FakeArm arm;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_TRUE(robot.fold());
  ASSERT_EQ(arm.moves.size(), 1U);
  expectAt(arm.at, config().tuck);

  arm.dead_from_move = 2;
  EXPECT_FALSE(robot.fold());
}

TEST(Fold, RemembersTheWayOutUntilTheArmMovesAgain)
{
  FakeArm arm;
  arm.shelf = {red(), green()};
  // Stops on the way to the box, and answers again only after the pick and the first fold
  arm.dead_from_move = 3;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::NOT_FOLDED);
  const GripperPose out{0.29, 0.0, kGraspZ, 0.0};
  arm.moves.clear();
  arm.dead_from_move = 1;
  EXPECT_FALSE(robot.fold());
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::NOT_FOLDED);
  // Nothing else is tried as long as the gripper is between the boxes
  ASSERT_FALSE(arm.moves.empty());
  for (const auto & move : arm.moves) {
    expectAt(move, out);
  }
  arm.dead_from_move = 0;
  arm.moves.clear();
  EXPECT_TRUE(robot.fold());
  ASSERT_EQ(arm.moves.size(), 2U);
  expectAt(arm.moves[0], out);
  expectAt(arm.moves[1], config().tuck);
}

TEST(Fold, TellsThePlannerAboutABoxFromAnEarlierRun)
{
  FakeArm arm;
  arm.open = false;
  arm.held = red();
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_TRUE(robot.fold());
  EXPECT_TRUE(arm.carrying);
}

TEST(Fold, BacksOutFirstAfterAPickThatBrokeOff)
{
  FakeArm arm;
  arm.shelf = {red(), green()};
  arm.throw_at_move = 3;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_THROW(robot.pick("red", kQuiet), std::runtime_error);
  EXPECT_TRUE(robot.fold());
  ASSERT_EQ(arm.moves.size(), 5U);
  expectAt(arm.moves[3], {0.29, 0.0, kGraspZ, 0.0});
  expectAt(arm.moves[4], config().tuck);
}

TEST(Pick, WorksAgainAfterThePlannerRefusedObstaclesOnce)
{
  // Detach and clear, then the boxes to stay clear of, then two before the lift
  for (int refused = 1; refused <= 3; ++refused) {
    FakeArm arm;
    arm.shelf = {red()};
    arm.refuse_scene = refused;
    PickPlace robot(config(), kinematics(), arm);
    EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED) << refused;
  }
}

TEST(Pick, RefusedObstaclesWithABoxInTheGripperKeepIt)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.refuse_scene = 4;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  EXPECT_TRUE(arm.held);
}

TEST(Pick, FindsABoxLeftInTheGripperByAnEarlierRun)
{
  FakeArm arm;
  arm.open = false;
  arm.held = red();
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::ALREADY_HOLDING);
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::PLACED);
}

TEST(Pick, FailedLiftDoesNotDropTheBox)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.fail_move = 4;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::PICKED);
  EXPECT_EQ(report.attempts, 1);
  EXPECT_TRUE(arm.held);
}

TEST(Pick, ReportsAnArmThatDoesNotAnswer)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.detector_works = false;
  PickPlace robot(config(), kinematics(), arm);
  EXPECT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::ARM_FAILED);

  FakeArm stuck;
  stuck.shelf = {red()};
  stuck.gripper_works = false;
  PickPlace other(config(), kinematics(), stuck);
  EXPECT_EQ(other.pick("red", kQuiet).outcome, PickOutcome::ARM_FAILED);
}

TEST(Pick, RefusedWhileABoxIsInTheGripper)
{
  FakeArm arm;
  arm.shelf = {red(), green()};
  PickPlace robot(config(), kinematics(), arm);
  ASSERT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
  const auto moves = arm.moves.size();
  EXPECT_EQ(robot.pick("green", kQuiet).outcome, PickOutcome::ALREADY_HOLDING);
  EXPECT_EQ(arm.moves.size(), moves);
  EXPECT_TRUE(arm.held);
}

TEST(Pick, CancelStopsTheAttemptsAndFoldsTheArm)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.cancel_at_move = 2;
  PickPlace robot(config(), kinematics(), arm);
  const auto report = robot.pick("red", kQuiet);
  EXPECT_EQ(report.outcome, PickOutcome::CANCELED);
  EXPECT_EQ(arm.moves.size(), 3U);
  expectAt(arm.at, config().tuck);
}

TEST(Pick, ReportsEachStage)
{
  FakeArm arm;
  arm.shelf = {red()};
  arm.misses = 1;
  PickPlace robot(config(), kinematics(), arm);
  std::vector<std::string> stages;
  robot.pick(
    "red", [&](const std::string & stage, int attempt) {
      stages.push_back(stage + std::to_string(attempt));
    });
  const std::vector<std::string> expected{
    "LOOKING1", "APPROACHING1", "GRASPING1", "LOOKING2", "APPROACHING2", "GRASPING2", "LIFTING2",
    "TUCKING2"};
  EXPECT_EQ(stages, expected);
}

class Place : public ::testing::Test
{
protected:
  // Starts with the red box in the gripper and an empty shelf in front
  void SetUp() override
  {
    arm.shelf = {red()};
    ASSERT_EQ(robot.pick("red", kQuiet).outcome, PickOutcome::PICKED);
    arm.moves.clear();
  }

  FakeArm arm;
  PickPlace robot{config(), kinematics(), arm};
};

TEST_F(Place, UsesTheMiddleSlotFirst)
{
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::PLACED);
  ASSERT_EQ(arm.shelf.size(), 1U);
  EXPECT_DOUBLE_EQ(arm.shelf[0].x, 0.37);
  EXPECT_DOUBLE_EQ(arm.shelf[0].y, 0.0);
  EXPECT_FALSE(arm.carrying);
  // Look, above the slot, down with a 4 mm gap, back off, look again, tuck
  ASSERT_EQ(arm.moves.size(), 6U);
  expectAt(arm.moves[1], {0.35, 0.0, 0.499, 0.0});
  expectAt(arm.moves[2], {0.37, 0.0, 0.449, 0.0});
  expectAt(arm.moves[5], config().tuck);
}

TEST_F(Place, SkipsSlotsThatAreTaken)
{
  // Not in the middle of its slot, but too close for the open fingers
  arm.shelf = {green(0.36, 0.01), green(0.37, -0.12)};
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::PLACED);
  EXPECT_DOUBLE_EQ(arm.shelf.back().y, 0.12);
}

TEST_F(Place, KeepsTheBoxWhenThereIsNoSpace)
{
  arm.shelf = {green(0.37, -0.12), green(0.37, 0.0), green(0.37, 0.12)};
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::NO_SPACE);
  EXPECT_TRUE(arm.held);
  EXPECT_TRUE(arm.carrying);
  expectAt(arm.at, config().tuck);
}

TEST_F(Place, NoticesABoxThatFellOnTheWay)
{
  arm.slip_at_move = 2;
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::NOT_HOLDING);
  EXPECT_FALSE(arm.carrying);
}

TEST_F(Place, ChecksThatTheBoxStandsInTheSlot)
{
  arm.lose_placed = true;
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::NOT_SEEN);
}

TEST_F(Place, NothingToPlaceAfterwards)
{
  ASSERT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::PLACED);
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::NOT_HOLDING);
}

TEST_F(Place, FailedMoveKeepsTheBox)
{
  arm.fail_move = 3;
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::ARM_FAILED);
  EXPECT_TRUE(arm.held);
  expectAt(arm.at, config().tuck);
}

TEST_F(Place, CancelKeepsTheBox)
{
  arm.cancel_at_move = 2;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::CANCELED);
  EXPECT_NE(report.message.find("in the gripper"), std::string::npos);
  EXPECT_TRUE(arm.held);
  expectAt(arm.at, config().tuck);
}

TEST_F(Place, CancelAfterLettingGoSaysSo)
{
  arm.cancel_at_move = 4;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::CANCELED);
  EXPECT_NE(report.message.find("letting go"), std::string::npos);
  EXPECT_FALSE(arm.held);
  // Backs off from the box before folding
  ASSERT_EQ(arm.moves.size(), 6U);
  expectAt(arm.moves[4], {0.29, 0.0, 0.449, 0.0});
  expectAt(arm.moves[5], config().tuck);
}

TEST_F(Place, ReportsAGripperThatDoesNotAnswer)
{
  arm.gripper_works = false;
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::ARM_FAILED);
  EXPECT_TRUE(arm.held);
  EXPECT_TRUE(arm.moves.empty());
}

TEST_F(Place, ReportsAPlannerThatRefusesObstacles)
{
  arm.refuse_scene = arm.scenes + 1;
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::ARM_FAILED);
  EXPECT_TRUE(arm.held);
  expectAt(arm.at, config().tuck);
}

TEST_F(Place, ReportsAnArmThatDoesNotFold)
{
  arm.dead_from_move = 6;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::NOT_FOLDED);
  // The box is where it belongs all the same
  EXPECT_NE(report.message.find("placed the box"), std::string::npos);
}

TEST_F(Place, KeepsTheBoxInAGripperThatDoesNotOpen)
{
  arm.refuse_open = 1;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::ARM_FAILED);
  EXPECT_NE(report.message.find("did not open"), std::string::npos);
  EXPECT_TRUE(arm.carrying);
  // Up again with the box, not back through the ones beside it
  ASSERT_EQ(arm.moves.size(), 5U);
  expectAt(arm.moves[3], {0.35, 0.0, 0.499, 0.0});
  expectAt(arm.moves[4], config().tuck);
  EXPECT_EQ(robot.place(kQuiet).outcome, PlaceOutcome::PLACED);
}

TEST_F(Place, CancelIsHonestAboutAGripperThatDoesNotAnswer)
{
  arm.cancel_after_move = 2;
  arm.gripper_dies_at_move = 2;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::CANCELED);
  EXPECT_NE(report.message.find("may still"), std::string::npos);
}

TEST_F(Place, CancelSaysWhatBecameOfTheBox)
{
  // Falls out on the way to the slot, and the cancel comes before anyone notices
  arm.slip_at_move = 2;
  arm.cancel_after_move = 2;
  const auto report = robot.place(kQuiet);
  EXPECT_EQ(report.outcome, PlaceOutcome::CANCELED);
  EXPECT_NE(report.message.find("fell"), std::string::npos);
}

TEST(PickPlaceConfig, RejectsSettingsThatCannotWork)
{
  FakeArm arm;
  auto c = config();
  c.max_attempts = 0;
  EXPECT_THROW(PickPlace(c, kinematics(), arm), std::invalid_argument);
  c = config();
  c.slot_offsets_m.clear();
  EXPECT_THROW(PickPlace(c, kinematics(), arm), std::invalid_argument);
  c = config();
  c.slot_offsets_m = {0.0, 0.5};
  EXPECT_THROW(PickPlace(c, kinematics(), arm), std::invalid_argument);
  c = config();
  c.look.x = 0.9;
  EXPECT_THROW(PickPlace(c, kinematics(), arm), std::invalid_argument);
}
