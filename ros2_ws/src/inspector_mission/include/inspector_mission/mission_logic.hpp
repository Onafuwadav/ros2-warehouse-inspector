// Mission state machine: navigation, marker and focus events in, next goal or shelf result out

// Free of ROS so gtest can run whole missions in microseconds

//   IDLE -- start() --> NAVIGATING -- nav ok --> INSPECTING -- decided --> NAVIGATING -- next/done
//                         |
//                         +-- nav failed --> record NAV_FAILED -- next/done
//   at any state -- cancel() --> ABORTED

#ifndef INSPECTOR_MISSION__MISSION_LOGIC_HPP_
#define INSPECTOR_MISSION__MISSION_LOGIC_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace inspector_mission
{

enum class State
{
  IDLE,
  NAVIGATING,
  INSPECTING,
  DONE,
  ABORTED,
};

std::string toString(State state);

// inspection pose
struct Waypoint
{
  std::string shelf;
  std::string side;
  int marker_id = -1;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// inspection_waypoints.yaml -> waypoints in the map frame, in patrol order
// Throws std::runtime_error if the file is missing or an entry is incomplete
std::vector<Waypoint> loadWaypoints(const std::string & path);

// Marker centre in the map frame (m)
struct MarkerPosition
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// warehouse_markers.yaml (world frame + spawn_pose) -> marker id to position in the map frame
// Throws std::runtime_error if the file is missing, incomplete or repeats a marker id
std::map<int, MarkerPosition> loadMarkerPositions(const std::string & path);

// Same values as the status constants in InspectionResult.msg
enum class ResultStatus : std::uint8_t
{
  OK = 0,
  MISSING = 1,
  BLURRY = 2,
  WRONG_ID = 3,
  NAV_FAILED = 4,
};

struct Result
{
  Waypoint waypoint;
  int observed_marker_id = -1;
  ResultStatus status = ResultStatus::MISSING;
  double best_focus = 0.0;
  double dwell_time_s = 0.0;
  // Mean distance between measured and ground truth marker position (m), -1 if never measured
  double marker_position_error_m = -1.0;
};

struct MissionConfig
{
  double inspect_timeout_s = 5.0;
  int min_detections = 3;
  // Tenengrad score below which a seen marker is BLURRY; focus_node sends the value in use
  double focus_threshold = 0.0;
};

struct Command
{
  std::optional<Result> result;   // publish InspectionResult
  std::optional<Waypoint> goal;   // send to Nav2 as NavigateToPose
  bool finished = false;          // mission over - send action result
};

class MissionLogic
{
public:
  // Throws std::invalid_argument if min_detections is below 1 or the timeout is not above 0
  explicit MissionLogic(MissionConfig config = MissionConfig{});

  // now_s is ROS time in s
  Command start(const std::vector<Waypoint> & route, double now_s);
  Command cancel();

  Command onNavSucceeded(double now_s);
  Command onNavFailed(double now_s);
  Command onMarkersSeen(const std::vector<int> & ids, double now_s);
  Command onFocusScore(double score, double now_s);
  // Call before onMarkersSeen for the same frame so the last frame's error counts
  void onMarkerPositionError(int marker_id, double error_m);
  Command onTick(double now_s);

  State state() const {return state_;}
  std::size_t index() const {return index_;}
  std::size_t size() const {return route_.size();}
  const std::vector<Result> & results() const {return results_;}
  std::string getCurrentShelf() const;
  // Marker the robot is looking for right now, empty unless INSPECTING
  std::optional<int> expectedMarkerId() const;
  // Image stamp (ROS time in s) -> true if the frame was taken during this inspection
  bool acceptsFrame(double stamp_s) const;
  const MissionConfig & config() const {return config_;}
  void setFocusThreshold(double threshold) {config_.focus_threshold = threshold;}

private:
  MissionConfig config_;
  State state_ = State::IDLE;
  std::vector<Waypoint> route_;
  std::size_t index_ = 0;
  std::vector<Result> results_;

  Command advance(const Result & r);
  Command next();
  // OK or BLURRY once the marker and a focus score are in, otherwise nothing yet
  Command decide(double now_s);
  Result makeResult(ResultStatus status, double now_s) const;
  void resetCounters();

  double arrived_at_s_ = 0.0;
  int consecutive_hits_ = 0;
  int last_wrong_id_ = -1;
  double best_focus_ = 0.0;
  bool focus_scored_ = false;
  double position_error_sum_m_ = 0.0;
  int position_error_count_ = 0;
};

}  // namespace inspector_mission

#endif  // INSPECTOR_MISSION__MISSION_LOGIC_HPP_
