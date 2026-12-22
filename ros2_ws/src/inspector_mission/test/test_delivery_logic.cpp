// Unit tests for DeliveryLogic and the station loader

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "inspector_mission/delivery_logic.hpp"

using inspector_mission::DeliveryCommand;
using inspector_mission::DeliveryLogic;
using inspector_mission::DeliveryOutcome;
using inspector_mission::DeliveryState;
using inspector_mission::DeliveryStep;
using inspector_mission::PickEnd;
using inspector_mission::PlaceEnd;

namespace
{

void expectStep(const DeliveryCommand & command, DeliveryStep step, const std::string & station)
{
  EXPECT_EQ(static_cast<int>(command.step), static_cast<int>(step));
  EXPECT_EQ(command.station, station);
}

// Logic of a robot that has folded its arm and is on its way to the first source
DeliveryLogic onTheWay(const std::vector<std::string> & sources)
{
  DeliveryLogic logic;
  logic.start(sources, "loading_bay");
  logic.onFolded(true, "");
  return logic;
}

// Logic of a robot that carries a box from shelf_A1 and has docked at the loading bay
DeliveryLogic atDestination()
{
  auto logic = onTheWay({"shelf_A1"});
  logic.onDocked(true);
  logic.onPicked(PickEnd::PICKED, 1, "");
  logic.onUndocked();
  logic.onDocked(true);
  return logic;
}

class StationFile : public ::testing::Test
{
protected:
  std::string write(const std::string & text)
  {
    std::ofstream(path_) << text;
    return path_;
  }

  void TearDown() override {std::remove(path_.c_str());}

  const std::string path_ = ::testing::TempDir() + "delivery_logic_docks.yaml";
};

}  // namespace

TEST(DeliveryLogic, CarriesABoxFromSourceToDestination)
{
  DeliveryLogic logic;
  expectStep(logic.start({"shelf_A1"}, "loading_bay"), DeliveryStep::FOLD, "shelf_A1");
  EXPECT_EQ(logic.state(), DeliveryState::FOLDING);
  expectStep(logic.onFolded(true, ""), DeliveryStep::DOCK, "shelf_A1");
  EXPECT_EQ(logic.state(), DeliveryState::TO_SOURCE);
  expectStep(logic.onDocked(true), DeliveryStep::PICK, "shelf_A1");
  expectStep(logic.onPicked(PickEnd::PICKED, 2, ""), DeliveryStep::UNDOCK, "shelf_A1");
  expectStep(logic.onUndocked(), DeliveryStep::DOCK, "loading_bay");
  EXPECT_EQ(logic.state(), DeliveryState::TO_DESTINATION);
  expectStep(logic.onDocked(true), DeliveryStep::PLACE, "loading_bay");
  expectStep(logic.onPlaced(PlaceEnd::PLACED, ""), DeliveryStep::UNDOCK, "loading_bay");
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(logic.state(), DeliveryState::DONE);
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::DELIVERED);
  EXPECT_EQ(logic.pickedFrom(), "shelf_A1");
  EXPECT_EQ(logic.pickAttempts(), 2);
}

TEST(DeliveryLogic, LooksAtTheNextSourceWhenTheBoxIsNotThere)
{
  auto logic = onTheWay({"shelf_A1", "shelf_A2"});
  logic.onDocked(true);
  expectStep(logic.onPicked(PickEnd::NOT_FOUND, 1, ""), DeliveryStep::UNDOCK, "shelf_A1");
  expectStep(logic.onUndocked(), DeliveryStep::DOCK, "shelf_A2");
  logic.onDocked(true);
  logic.onPicked(PickEnd::PICKED, 1, "");
  EXPECT_EQ(logic.pickedFrom(), "shelf_A2");
  EXPECT_EQ(logic.pickAttempts(), 2);
}

TEST(DeliveryLogic, NotFoundOnceEverySourceWasLookedAt)
{
  auto logic = onTheWay({"shelf_A1"});
  logic.onDocked(true);
  logic.onPicked(PickEnd::NOT_FOUND, 1, "");
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::NOT_FOUND);
  EXPECT_EQ(logic.pickedFrom(), "");
}

TEST(DeliveryLogic, UnreachableSourceIsSkippedButRemembered)
{
  auto logic = onTheWay({"shelf_A1", "shelf_A2"});
  expectStep(logic.onDocked(false), DeliveryStep::DOCK, "shelf_A2");
  logic.onDocked(true);
  logic.onPicked(PickEnd::NOT_FOUND, 1, "");
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "shelf_A2");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::DOCK_FAILED);
  EXPECT_NE(logic.message().find("shelf_A1"), std::string::npos);
}

TEST(DeliveryLogic, FailedPickBacksOutBeforeItEnds)
{
  auto logic = onTheWay({"shelf_A1", "shelf_A2"});
  logic.onDocked(true);
  expectStep(logic.onPicked(PickEnd::FAILED, 3, "slipped"), DeliveryStep::UNDOCK, "shelf_A1");
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::PICK_FAILED);
  EXPECT_EQ(logic.message(), "slipped");
}

TEST(DeliveryLogic, FullDestinationSendsTheBoxBack)
{
  auto logic = atDestination();
  expectStep(logic.onPlaced(PlaceEnd::NO_SPACE, ""), DeliveryStep::UNDOCK, "loading_bay");
  expectStep(logic.onUndocked(), DeliveryStep::DOCK, "shelf_A1");
  expectStep(logic.onDocked(true), DeliveryStep::PLACE, "shelf_A1");
  expectStep(logic.onPlaced(PlaceEnd::PLACED, ""), DeliveryStep::UNDOCK, "shelf_A1");
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::RETURNED);
  EXPECT_EQ(logic.message(), "loading_bay is full");
}

TEST(DeliveryLogic, UnreachableDestinationSendsTheBoxBack)
{
  auto logic = onTheWay({"shelf_A1"});
  logic.onDocked(true);
  logic.onPicked(PickEnd::PICKED, 1, "");
  logic.onUndocked();
  expectStep(logic.onDocked(false), DeliveryStep::DOCK, "shelf_A1");
  // Neither end can be reached, so there is nowhere left to go
  expectStep(logic.onDocked(false), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::DOCK_FAILED);
}

TEST(DeliveryLogic, NoSpaceAtBothEndsIsAFailedPlace)
{
  auto logic = atDestination();
  logic.onPlaced(PlaceEnd::NO_SPACE, "");
  logic.onUndocked();
  logic.onDocked(true);
  expectStep(logic.onPlaced(PlaceEnd::NO_SPACE, "taken"), DeliveryStep::UNDOCK, "shelf_A1");
  logic.onUndocked();
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::PLACE_FAILED);
}

TEST(DeliveryLogic, FailedPlaceIsNotADelivery)
{
  auto logic = atDestination();
  expectStep(logic.onPlaced(PlaceEnd::FAILED, "dropped"), DeliveryStep::UNDOCK, "loading_bay");
  logic.onUndocked();
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::PLACE_FAILED);
  EXPECT_EQ(logic.message(), "dropped");
}

TEST(DeliveryLogic, CancelEndsTheDeliveryAfterTheRunningStep)
{
  auto logic = onTheWay({"shelf_A1", "shelf_A2"});
  logic.cancel();
  EXPECT_EQ(logic.state(), DeliveryState::TO_SOURCE);
  expectStep(logic.onDocked(false), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::CANCELED);
}

TEST(DeliveryLogic, CancelRemembersABoxThatWasAlreadyPicked)
{
  auto logic = onTheWay({"shelf_A1"});
  logic.onDocked(true);
  logic.cancel();
  expectStep(logic.onPicked(PickEnd::PICKED, 1, ""), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::CANCELED);
  EXPECT_EQ(logic.pickedFrom(), "shelf_A1");
}

TEST(DeliveryLogic, CancelOnTheWayStopsWithTheBoxInTheGripper)
{
  auto leaving = onTheWay({"shelf_A1"});
  leaving.onDocked(true);
  leaving.onPicked(PickEnd::PICKED, 1, "");
  auto driving = leaving;
  leaving.cancel();
  expectStep(leaving.onUndocked(), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(leaving.outcome(), DeliveryOutcome::CANCELED);
  EXPECT_NE(leaving.message().find("shelf_A1"), std::string::npos);

  driving.onUndocked();
  driving.cancel();
  expectStep(driving.onDocked(false), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(driving.outcome(), DeliveryOutcome::CANCELED);
  EXPECT_EQ(driving.pickedFrom(), "shelf_A1");
}

TEST(DeliveryLogic, CancelWhilePlacingDependsOnWhetherTheBoxWasPutDown)
{
  auto kept = atDestination();
  auto placed = kept;
  kept.cancel();
  expectStep(kept.onPlaced(PlaceEnd::FAILED, "let go"), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(kept.outcome(), DeliveryOutcome::CANCELED);
  // Where the box is now is something only the arm can tell
  EXPECT_NE(kept.message().find("let go"), std::string::npos);
  EXPECT_EQ(kept.message().find("gripper"), std::string::npos);

  placed.cancel();
  // Already done, but the robot stays where it is
  expectStep(placed.onPlaced(PlaceEnd::PLACED, ""), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(placed.outcome(), DeliveryOutcome::DELIVERED);
}

TEST(DeliveryLogic, CancelWhilePickingPassesOnWhatTheArmSays)
{
  auto logic = onTheWay({"shelf_A1"});
  logic.onDocked(true);
  logic.cancel();
  logic.onPicked(PickEnd::FAILED, 1, "it may hold a box");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::CANCELED);
  EXPECT_NE(logic.message().find("it may hold a box"), std::string::npos);
}

TEST(DeliveryLogic, NeverDrivesWithTheArmStretchedOut)
{
  DeliveryLogic folding;
  folding.start({"shelf_A1", "shelf_A2"}, "loading_bay");
  expectStep(folding.onFolded(false, "stuck"), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(folding.outcome(), DeliveryOutcome::ARM_FAILED);
  EXPECT_EQ(folding.message(), "stuck");

  auto picking = onTheWay({"shelf_A1", "shelf_A2"});
  picking.onDocked(true);
  auto canceled = picking;
  expectStep(
    picking.onPicked(PickEnd::NOT_FOLDED, 1, "stuck"), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(picking.outcome(), DeliveryOutcome::ARM_FAILED);
  EXPECT_EQ(picking.message(), "stuck");

  // The next one to use the robot has to know, so it counts for more than the cancel
  canceled.cancel();
  canceled.onPicked(PickEnd::NOT_FOLDED, 1, "stuck");
  EXPECT_EQ(canceled.outcome(), DeliveryOutcome::ARM_FAILED);

  auto placing = atDestination();
  expectStep(placing.onPlaced(PlaceEnd::NOT_FOLDED, "stuck"), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(placing.outcome(), DeliveryOutcome::ARM_FAILED);
}

TEST(DeliveryLogic, CancelWhileFoldingStopsBeforeTheFirstDrive)
{
  DeliveryLogic logic;
  logic.start({"shelf_A1"}, "loading_bay");
  logic.cancel();
  expectStep(logic.onFolded(true, ""), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::CANCELED);
}

TEST(DeliveryLogic, CancelWhileBringingTheBoxBackStops)
{
  auto logic = atDestination();
  logic.onPlaced(PlaceEnd::NO_SPACE, "");
  logic.cancel();
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::CANCELED);
}

TEST(DeliveryLogic, ReportsOutOfTurnDoNotStartAnything)
{
  DeliveryLogic idle;
  expectStep(idle.onDocked(true), DeliveryStep::FINISH, "");
  EXPECT_EQ(idle.state(), DeliveryState::IDLE);

  auto logic = onTheWay({"shelf_A1"});
  expectStep(logic.onPlaced(PlaceEnd::PLACED, ""), DeliveryStep::FINISH, "shelf_A1");
  EXPECT_NE(logic.outcome(), DeliveryOutcome::DELIVERED);
}

TEST(DeliveryLogic, EveryStateHasItsOwnName)
{
  const std::map<DeliveryState, std::string> names{
    {DeliveryState::IDLE, "IDLE"},
    {DeliveryState::FOLDING, "FOLDING"},
    {DeliveryState::TO_SOURCE, "TO_SOURCE"},
    {DeliveryState::PICKING, "PICKING"},
    {DeliveryState::LEAVING_SOURCE, "LEAVING_SOURCE"},
    {DeliveryState::TO_DESTINATION, "TO_DESTINATION"},
    {DeliveryState::PLACING, "PLACING"},
    {DeliveryState::LEAVING_DESTINATION, "LEAVING_DESTINATION"},
    {DeliveryState::DONE, "DONE"}};
  for (const auto & [state, name] : names) {
    EXPECT_EQ(toString(state), name);
  }
}

TEST(DeliveryLogic, CancelWhileBackingOutKeepsTheOutcome)
{
  auto logic = atDestination();
  logic.onPlaced(PlaceEnd::PLACED, "");
  logic.cancel();
  expectStep(logic.onUndocked(), DeliveryStep::FINISH, "loading_bay");
  EXPECT_EQ(logic.outcome(), DeliveryOutcome::DELIVERED);
}

TEST(DeliveryLogic, StartForgetsTheLastDelivery)
{
  auto logic = atDestination();
  logic.onPlaced(PlaceEnd::PLACED, "");
  logic.cancel();
  logic.onUndocked();
  expectStep(logic.start({"shelf_B1"}, "loading_bay"), DeliveryStep::FOLD, "shelf_B1");
  EXPECT_EQ(logic.pickedFrom(), "");
  EXPECT_EQ(logic.pickAttempts(), 0);
  expectStep(logic.onFolded(true, ""), DeliveryStep::DOCK, "shelf_B1");
}

TEST(DeliveryLogic, RejectsRoutesThatMakeNoSense)
{
  DeliveryLogic logic;
  EXPECT_THROW(logic.start({}, "loading_bay"), std::invalid_argument);
  EXPECT_THROW(logic.start({"shelf_A1"}, ""), std::invalid_argument);
  EXPECT_THROW(logic.start({"shelf_A1", "shelf_A2"}, "shelf_A2"), std::invalid_argument);
}

TEST_F(StationFile, GivesTheMarkerAndHeadingOfEachStation)
{
  const auto stations = inspector_mission::loadStations(
    write(
      "docks:\n  shelf_A1: {pose: [2.4, 0.6, 1.5], id: \"0\"}\n"
      "  loading_bay: {pose: [-0.1, 1.9, 3.0], id: \"16\"}\n"));
  ASSERT_EQ(stations.size(), 2u);
  EXPECT_EQ(stations.at("shelf_A1").marker_id, 0);
  EXPECT_DOUBLE_EQ(stations.at("shelf_A1").heading_rad, 1.5);
  EXPECT_EQ(stations.at("loading_bay").marker_id, 16);
  EXPECT_DOUBLE_EQ(stations.at("loading_bay").heading_rad, 3.0);
  EXPECT_EQ(inspector_mission::shelvesOf(stations), std::vector<std::string>{"shelf_A1"});
}

TEST_F(StationFile, RejectsFilesItCannotUse)
{
  EXPECT_THROW(inspector_mission::loadStations(path_ + ".missing"), std::runtime_error);
  for (const std::string text : {
    "", "docks:\n", "docks: {}\n",
    "docks:\n  shelf_A1: {pose: [1, 2, 3]}\n",
    "docks:\n  shelf_A1: {id: \"0\"}\n",
    "docks:\n  shelf_A1: {pose: [1, 2], id: \"0\"}\n",
    "docks:\n  shelf_A1: {pose: [1, 2, .nan], id: \"0\"}\n",
    "docks:\n  shelf_A1: {pose: [1, 2, 3], id: left}\n",
    "docks:\n  shelf_A1: {pose: [1, 2, 3], id: \"0\"}\n"
    "  shelf_A2: {pose: [1, 2, 3], id: \"0\"}\n"})
  {
    EXPECT_THROW(inspector_mission::loadStations(write(text)), std::runtime_error) << text;
  }
}

TEST_F(StationFile, ErrorsDoNotShowWhereTheFileIs)
{
  try {
    inspector_mission::loadStations(path_ + ".missing");
    FAIL() << "a missing file was accepted";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string(e.what()).find('/'), std::string::npos) << e.what();
  }
}
