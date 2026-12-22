// Unit tests for the mission state machine

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "inspector_mission/mission_logic.hpp"

using inspector_mission::loadMarkerPositions;
using inspector_mission::loadWaypoints;
using inspector_mission::MissionLogic;
using inspector_mission::ResultStatus;
using inspector_mission::State;
using inspector_mission::Waypoint;

namespace
{

// Writes text to a temp file for the life of the object
class TempYaml
{
public:
  explicit TempYaml(const std::string & text)
  : path(::testing::TempDir() + "test_mission_logic.yaml")
  {
    std::ofstream(path) << text;
  }
  ~TempYaml() {std::remove(path.c_str());}
  const std::string path;
};

// Text of the std::runtime_error thrown by load(), empty if nothing was thrown
template<typename Load>
std::string errorOf(Load load)
{
  try {
    load();
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}

std::vector<Waypoint> twoWaypoints()
{
  return {
    Waypoint{"shelf_A1", "aisle", 0, 2.4, 0.1, 1.57},
    Waypoint{"shelf_A2", "aisle", 1, 4.8, 0.1, 1.57},
  };
}

}  // namespace

TEST(Waypoints, LoadsYamlList)
{
  const TempYaml file(
    "waypoints:\n"
    "  - {shelf: shelf_A1, side: aisle, marker_id: 0, x: 1.0, y: 2.0, yaw: 0.5}\n");
  const auto wps = loadWaypoints(file.path);
  ASSERT_EQ(wps.size(), 1u);
  EXPECT_EQ(wps[0].shelf, "shelf_A1");
  EXPECT_EQ(wps[0].marker_id, 0);
  EXPECT_DOUBLE_EQ(wps[0].y, 2.0);
}

TEST(Waypoints, IncompleteEntryOrMissingListThrows)
{
  for (const std::string text : {
    "waypoints:\n  - {shelf: shelf_A1, marker_id: 0, x: 1.0, y: 2.0}\n",
    "waypoints:\n  - {shelf: shelf_A1, marker_id: zero, x: 1.0, y: 2.0, yaw: 0.0}\n",
    "waypoints: 3\n", "markers: []\n", "just text\n", "waypoints: [\n", ""})
  {
    const TempYaml file(text);
    EXPECT_THROW(loadWaypoints(file.path), std::runtime_error) << text;
  }
}

TEST(Waypoints, ErrorsNameTheFileWithoutItsFolder)
{
  const auto missing = errorOf([] {loadWaypoints("/some_folder/waypoints.yaml");});
  EXPECT_NE(missing.find("waypoints.yaml"), std::string::npos);
  EXPECT_EQ(missing.find("some_folder"), std::string::npos);

  const TempYaml file("waypoints: [\n");
  const auto broken = errorOf([&] {loadWaypoints(file.path);});
  EXPECT_NE(broken.find("test_mission_logic.yaml"), std::string::npos);
  EXPECT_EQ(broken.find(::testing::TempDir()), std::string::npos);
}

TEST(Mission, StartsIdle)
{
  MissionLogic logic;
  EXPECT_EQ(logic.state(), State::IDLE);
}

TEST(Mission, CancelAborts)
{
  MissionLogic logic;
  const auto cmd = logic.cancel();
  EXPECT_TRUE(cmd.finished);
  EXPECT_EQ(logic.state(), State::ABORTED);
}

TEST(Mission, StartSendsFirstGoal)
{
  MissionLogic logic;
  const auto cmd = logic.start(twoWaypoints(), 0.0);
  ASSERT_TRUE(cmd.goal.has_value());
  EXPECT_EQ(cmd.goal->shelf, "shelf_A1");
  EXPECT_EQ(logic.state(), State::NAVIGATING);
}

TEST(Mission, SeenAndSharpGivesOk)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);
  logic.onNavSucceeded(1.0);
  logic.onFocusScore(logic.config().focus_threshold + 1.0, 1.1);
  inspector_mission::Command cmd;
  for (int i = 0; i < logic.config().min_detections; ++i) {
    cmd = logic.onMarkersSeen({0}, 1.2 + 0.1 * i);
  }
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::OK);
  ASSERT_TRUE(cmd.goal.has_value());
  EXPECT_EQ(cmd.goal->shelf, "shelf_A2");
}

TEST(Mission, TimeoutGivesMissing)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);
  logic.onNavSucceeded(1.0);
  const auto cmd = logic.onTick(1.0 + logic.config().inspect_timeout_s + 0.1);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::MISSING);
}

TEST(Mission, NavFailureIsRecordedAndSkipped)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);
  const auto cmd = logic.onNavFailed(3.0);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::NAV_FAILED);
  ASSERT_TRUE(cmd.goal.has_value());
}

TEST(Mission, LastWaypointFinishes)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);

  auto cmd = logic.onNavFailed(1.0);
  ASSERT_TRUE(cmd.goal.has_value());
  EXPECT_FALSE(cmd.finished);

  cmd = logic.onNavFailed(2.0);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_FALSE(cmd.goal.has_value());
  EXPECT_TRUE(cmd.finished);
  EXPECT_EQ(logic.state(), State::DONE);
  EXPECT_EQ(logic.results().size(), 2u);
}

TEST(Mission, EmptyRouteFinishes)
{
  MissionLogic logic;
  auto cmd = logic.start({}, 0.0);

  EXPECT_TRUE(cmd.finished);
  EXPECT_FALSE(cmd.goal.has_value());
  EXPECT_EQ(logic.state(), State::DONE);
  EXPECT_TRUE(logic.results().empty());
}

TEST(Mission, GetCurrentShelf)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);

  auto name = logic.getCurrentShelf();
  ASSERT_FALSE(name.empty());
  EXPECT_EQ(name, "shelf_A1");

  logic.onNavFailed(1.0);
  name = logic.getCurrentShelf();
  ASSERT_FALSE(name.empty());
  EXPECT_EQ(name, "shelf_A2");

  logic.onNavFailed(2.0);
  name = logic.getCurrentShelf();
  EXPECT_EQ(logic.state(), State::DONE);
  EXPECT_EQ(name, "");
}

TEST(Mission, NoShelfAfterCancel)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);
  logic.cancel();
  EXPECT_EQ(logic.getCurrentShelf(), "");
}

TEST(Markers, ShiftsWorldPosesIntoMapFrame)
{
  const TempYaml file(
    "spawn_pose: {x: -6.0, y: 0.0, yaw: 0.0}\n"
    "markers:\n"
    "  - {id: 0, pose: {x: -3.6, y: 0.899, z: 0.22, yaw: -1.5708}}\n"
    "  - {id: 4, pose: {x: -3.6, y: -0.899, z: 0.22, yaw: 1.5708}}\n");
  const auto markers = loadMarkerPositions(file.path);
  ASSERT_EQ(markers.size(), 2u);
  EXPECT_NEAR(markers.at(0).x, 2.4, 1e-9);
  EXPECT_NEAR(markers.at(0).y, 0.899, 1e-9);
  EXPECT_NEAR(markers.at(4).y, -0.899, 1e-9);
  EXPECT_NEAR(markers.at(4).z, 0.22, 1e-9);
}

TEST(Markers, RotatedSpawnRotatesPositions)
{
  // Robot spawned at (1, 2) facing +y: a marker 1 m further along world +y is 1 m ahead (map +x)
  const TempYaml file(
    "spawn_pose: {x: 1.0, y: 2.0, yaw: 1.5707963267948966}\n"
    "markers:\n"
    "  - {id: 3, pose: {x: 1.0, y: 3.0, z: 0.0, yaw: 0.0}}\n");
  const auto markers = loadMarkerPositions(file.path);
  EXPECT_NEAR(markers.at(3).x, 1.0, 1e-9);
  EXPECT_NEAR(markers.at(3).y, 0.0, 1e-9);
}

TEST(Markers, MissingIncompleteOrRepeatedEntriesThrow)
{
  EXPECT_THROW(loadMarkerPositions("/nonexistent/markers.yaml"), std::runtime_error);
  const std::string spawn = "spawn_pose: {x: 1.0, y: 2.0, yaw: 0.0}\n";
  const std::string marker = "  - {id: 2, pose: {x: 1.0, y: 2.0, z: 0.3, yaw: 0.0}}\n";
  const std::vector<std::string> bad = {
    spawn,
    "markers:\n" + marker,
    "spawn_pose: {x: 1.0, y: 2.0}\nmarkers:\n" + marker,
    spawn + "markers:\n  - {id: 2, pose: {x: 1.0, y: 2.0}}\n",
    spawn + "markers:\n" + marker + marker,
  };
  for (const auto & text : bad) {
    const TempYaml file(text);
    EXPECT_THROW(loadMarkerPositions(file.path), std::runtime_error) << text;
  }
  const TempYaml good(spawn + "markers:\n" + marker);
  EXPECT_EQ(loadMarkerPositions(good.path).size(), 1u);
}

namespace
{

constexpr double kThreshold = 500.0;
constexpr double kSharp = 600.0;
constexpr double kBlurred = 400.0;

// Drive logic to INSPECTING at the first waypoint, which expects marker 0
void arrive(MissionLogic & logic)
{
  logic.setFocusThreshold(kThreshold);
  logic.start(twoWaypoints(), 0.0);
  logic.onNavSucceeded(1.0);
}

// Report marker id in enough frames in a row to settle the inspection -> last command
inspector_mission::Command seeMarker(MissionLogic & logic, int id, double from_s)
{
  inspector_mission::Command cmd;
  for (int i = 0; i < logic.config().min_detections; ++i) {
    cmd = logic.onMarkersSeen({id}, from_s + 0.1 * i);
  }
  return cmd;
}

}  // namespace

TEST(Mission, FocusDecidesOkOrBlurry)
{
  struct Case {double score; ResultStatus expected;};
  for (const auto & c : {Case{kSharp, ResultStatus::OK}, Case{kThreshold, ResultStatus::OK},
      Case{kBlurred, ResultStatus::BLURRY}})
  {
    MissionLogic logic;
    arrive(logic);
    logic.onFocusScore(c.score, 1.1);
    const auto cmd = seeMarker(logic, 0, 1.2);
    ASSERT_TRUE(cmd.result.has_value());
    EXPECT_EQ(cmd.result->status, c.expected) << c.score;
    EXPECT_EQ(cmd.result->observed_marker_id, 0);
  }
}

TEST(Mission, WaitsForFocusScoreBeforeDeciding)
{
  MissionLogic logic;
  arrive(logic);
  EXPECT_FALSE(seeMarker(logic, 0, 1.1).result.has_value());
  // Marker has settled already, so the late score decides on its own
  const auto cmd = logic.onFocusScore(kSharp, 1.5);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::OK);
  ASSERT_TRUE(cmd.goal.has_value());
  EXPECT_EQ(cmd.goal->shelf, "shelf_A2");
}

TEST(Mission, LateBlurredScoreGivesBlurry)
{
  MissionLogic logic;
  arrive(logic);
  seeMarker(logic, 0, 1.1);
  const auto cmd = logic.onFocusScore(kBlurred, 1.5);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::BLURRY);
}

TEST(Mission, OtherMarkerTimesOutWrongId)
{
  MissionLogic logic;
  arrive(logic);
  logic.onFocusScore(kSharp, 1.1);
  EXPECT_FALSE(seeMarker(logic, 7, 1.2).result.has_value());
  const auto cmd = logic.onTick(1.0 + logic.config().inspect_timeout_s + 0.1);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::WRONG_ID);
  EXPECT_EQ(cmd.result->observed_marker_id, 7);
}

TEST(Mission, MissedFrameRestartsTheCount)
{
  MissionLogic logic;
  arrive(logic);
  logic.onFocusScore(kSharp, 1.1);
  for (int i = 0; i < logic.config().min_detections - 1; ++i) {
    logic.onMarkersSeen({0}, 1.2);
  }
  logic.onMarkersSeen({}, 1.3);
  EXPECT_FALSE(logic.onMarkersSeen({0}, 1.4).result.has_value());
}

TEST(Mission, FramesFromBeforeArrivalAreNotAccepted)
{
  MissionLogic logic;
  logic.start(twoWaypoints(), 0.0);
  EXPECT_FALSE(logic.acceptsFrame(0.5));
  logic.onNavSucceeded(1.0);
  EXPECT_FALSE(logic.acceptsFrame(0.9));
  EXPECT_TRUE(logic.acceptsFrame(1.0));
  EXPECT_TRUE(logic.acceptsFrame(1.1));
}

TEST(Mission, BadConfigThrows)
{
  EXPECT_THROW(MissionLogic({5.0, 0, 0.0}), std::invalid_argument);
  EXPECT_THROW(MissionLogic({0.0, 3, 0.0}), std::invalid_argument);
  EXPECT_THROW(MissionLogic({std::nan(""), 3, 0.0}), std::invalid_argument);
  EXPECT_NO_THROW(MissionLogic({5.0, 1, 0.0}));
}

TEST(Mission, SeenButNeverScoredTimesOutBlurry)
{
  MissionLogic logic;
  arrive(logic);
  seeMarker(logic, 0, 1.1);
  const auto cmd = logic.onTick(1.0 + logic.config().inspect_timeout_s + 0.1);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::BLURRY);
}

TEST(Mission, ExpectedMarkerOnlyWhileInspecting)
{
  MissionLogic logic;
  EXPECT_FALSE(logic.expectedMarkerId().has_value());
  logic.start(twoWaypoints(), 0.0);
  EXPECT_FALSE(logic.expectedMarkerId().has_value());
  logic.onNavSucceeded(1.0);
  EXPECT_EQ(logic.expectedMarkerId(), 0);
}

TEST(Mission, PositionErrorIsMeanOfExpectedMarkerOnly)
{
  MissionLogic logic;
  arrive(logic);
  logic.onFocusScore(kSharp, 1.1);
  logic.onMarkerPositionError(0, 0.02);
  logic.onMarkerPositionError(0, 0.04);
  // Other ids, negative and NaN errors are ignored
  logic.onMarkerPositionError(5, 1.0);
  logic.onMarkerPositionError(0, -1.0);
  logic.onMarkerPositionError(0, std::nan(""));
  const auto cmd = seeMarker(logic, 0, 1.4);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_NEAR(cmd.result->marker_position_error_m, 0.03, 1e-12);
}

TEST(Mission, PositionErrorUnmeasuredIsMinusOne)
{
  MissionLogic logic;
  arrive(logic);
  const auto cmd = logic.onTick(1.0 + logic.config().inspect_timeout_s + 0.1);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->status, ResultStatus::MISSING);
  EXPECT_DOUBLE_EQ(cmd.result->marker_position_error_m, -1.0);
}

TEST(Mission, FocusAndPositionErrorResetBetweenWaypoints)
{
  MissionLogic logic;
  arrive(logic);
  logic.onFocusScore(kSharp, 1.1);
  logic.onMarkerPositionError(0, 0.5);
  ASSERT_TRUE(seeMarker(logic, 0, 1.3).result.has_value());

  logic.onNavSucceeded(5.0);
  logic.onFocusScore(kBlurred, 5.1);
  const auto cmd = seeMarker(logic, 1, 5.2);
  ASSERT_TRUE(cmd.result.has_value());
  EXPECT_EQ(cmd.result->waypoint.marker_id, 1);
  EXPECT_EQ(cmd.result->status, ResultStatus::BLURRY);
  EXPECT_DOUBLE_EQ(cmd.result->marker_position_error_m, -1.0);
}
