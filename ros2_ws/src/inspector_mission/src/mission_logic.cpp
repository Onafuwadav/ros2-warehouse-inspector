// Mission state machine rules and the YAML loaders for waypoints and marker ground truth

#include "inspector_mission/mission_logic.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace inspector_mission
{

std::string toString(State state)
{
  switch (state) {
    case State::IDLE: return "IDLE";
    case State::NAVIGATING: return "NAVIGATING";
    case State::INSPECTING: return "INSPECTING";
    case State::DONE: return "DONE";
    case State::ABORTED: return "ABORTED";
  }
  return "UNKNOWN";
}

namespace
{

// Path -> file name, so error messages never print a machine's folders
std::string fileName(const std::string & path)
{
  return std::filesystem::path(path).filename().string();
}

// YAML file and the key of the list it must hold -> parsed file
// Throws std::runtime_error if the file cannot be read or has no such list
YAML::Node loadFileWithList(const std::string & path, const std::string & key)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile &) {
    // This exception's own text holds the full path
    throw std::runtime_error("cannot open '" + fileName(path) + "'");
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot parse '" + fileName(path) + "': " + e.what());
  }
  if (!root.IsMap() || !root[key] || !root[key].IsSequence()) {
    throw std::runtime_error("'" + fileName(path) + "' has no '" + key + ":' list");
  }
  return root;
}

}  // namespace

std::vector<Waypoint> loadWaypoints(const std::string & path)
{
  const auto root = loadFileWithList(path, "waypoints");
  std::vector<Waypoint> out;
  for (const auto & node : root["waypoints"]) {
    Waypoint w;
    try {
      w.shelf = node["shelf"].as<std::string>();
      w.side = node["side"] ? node["side"].as<std::string>() : "";
      w.marker_id = node["marker_id"].as<int>();
      w.x = node["x"].as<double>();
      w.y = node["y"].as<double>();
      w.yaw = node["yaw"].as<double>();
    } catch (const YAML::Exception & e) {
      throw std::runtime_error("bad waypoint in '" + fileName(path) + "': " + e.what());
    }
    out.push_back(w);
  }
  return out;
}

std::map<int, MarkerPosition> loadMarkerPositions(const std::string & path)
{
  const auto root = loadFileWithList(path, "markers");

  // The map frame starts at the robot's spawn pose, so world = spawn + R(spawn_yaw) * map
  double spawn_x = 0.0;
  double spawn_y = 0.0;
  double spawn_yaw = 0.0;
  try {
    const auto spawn = root["spawn_pose"];
    spawn_x = spawn["x"].as<double>();
    spawn_y = spawn["y"].as<double>();
    spawn_yaw = spawn["yaw"].as<double>();
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(
            "missing or bad spawn_pose in '" + fileName(path) + "': " + e.what());
  }
  const double c = std::cos(spawn_yaw);
  const double s = std::sin(spawn_yaw);

  std::map<int, MarkerPosition> out;
  for (const auto & node : root["markers"]) {
    int id = -1;
    MarkerPosition m;
    try {
      id = node["id"].as<int>();
      const auto pose = node["pose"];
      const double dx = pose["x"].as<double>() - spawn_x;
      const double dy = pose["y"].as<double>() - spawn_y;
      m.x = c * dx + s * dy;
      m.y = -s * dx + c * dy;
      m.z = pose["z"].as<double>();
    } catch (const YAML::Exception & e) {
      throw std::runtime_error("bad marker in '" + fileName(path) + "': " + e.what());
    }
    if (!out.emplace(id, m).second) {
      throw std::runtime_error(
              "marker id " + std::to_string(id) + " is listed twice in '" + fileName(path) + "'");
    }
  }
  return out;
}

MissionLogic::MissionLogic(MissionConfig config)
: config_(config)
{
  // With 0 detections needed, an inspection would pass without ever seeing the marker
  if (config_.min_detections < 1) {
    throw std::invalid_argument("min_detections must be at least 1");
  }
  if (!std::isfinite(config_.inspect_timeout_s) || config_.inspect_timeout_s <= 0.0) {
    throw std::invalid_argument("inspect_timeout_s must be above 0");
  }
}

std::string MissionLogic::getCurrentShelf() const
{
  const bool active = state_ == State::NAVIGATING || state_ == State::INSPECTING;
  return (active && index_ < route_.size()) ? route_[index_].shelf : "";
}

std::optional<int> MissionLogic::expectedMarkerId() const
{
  if (state_ != State::INSPECTING) {return std::nullopt;}
  return route_[index_].marker_id;
}

bool MissionLogic::acceptsFrame(double stamp_s) const
{
  return state_ == State::INSPECTING && stamp_s >= arrived_at_s_;
}

Command MissionLogic::next()
{
  Command command;
  if (index_ < route_.size()) {
    state_ = State::NAVIGATING;
    command.goal = route_[index_];
  } else {
    state_ = State::DONE;
    command.finished = true;
  }
  return command;
}

Command MissionLogic::start(const std::vector<Waypoint> & route, [[maybe_unused]] double now_s)
{
  route_ = route;
  index_ = 0;
  results_.clear();
  return next();
}

Command MissionLogic::advance(const Result & r)
{
  results_.push_back(r);
  ++index_;
  Command command = next();
  command.result = r;
  return command;
}

Command MissionLogic::cancel()
{
  state_ = State::ABORTED;
  Command command;
  command.finished = true;
  return command;
}

void MissionLogic::resetCounters()
{
  consecutive_hits_ = 0;
  last_wrong_id_ = -1;
  best_focus_ = 0.0;
  focus_scored_ = false;
  position_error_sum_m_ = 0.0;
  position_error_count_ = 0;
}

Command MissionLogic::onNavSucceeded(double now_s)
{
  if (state_ != State::NAVIGATING) {return Command{};}
  state_ = State::INSPECTING;
  resetCounters();
  arrived_at_s_ = now_s;
  return Command{};
}

Result MissionLogic::makeResult(ResultStatus status, double now_s) const
{
  Result result;
  if (status != ResultStatus::NAV_FAILED) {
    result.dwell_time_s = now_s - arrived_at_s_;
    result.best_focus = best_focus_;
    if (position_error_count_ > 0) {
      result.marker_position_error_m = position_error_sum_m_ / position_error_count_;
    }
  }
  if (status == ResultStatus::OK || status == ResultStatus::BLURRY) {
    result.observed_marker_id = route_[index_].marker_id;
  } else if (status == ResultStatus::WRONG_ID) {
    result.observed_marker_id = last_wrong_id_;
  }

  result.status = status;
  result.waypoint = route_[index_];
  return result;
}

Command MissionLogic::decide(double now_s)
{
  // Without a focus score yet, 0 would look like a blurred image, so wait for one
  if (consecutive_hits_ < config_.min_detections || !focus_scored_) {return Command{};}
  const bool sharp = best_focus_ >= config_.focus_threshold;
  return advance(makeResult(sharp ? ResultStatus::OK : ResultStatus::BLURRY, now_s));
}

Command MissionLogic::onNavFailed(double now_s)
{
  if (state_ != State::NAVIGATING) {return Command{};}
  return advance(makeResult(ResultStatus::NAV_FAILED, now_s));
}

Command MissionLogic::onMarkersSeen(const std::vector<int> & ids, double now_s)
{
  if (state_ != State::INSPECTING) {return Command{};}
  const int expected_id = route_[index_].marker_id;
  const bool seen = (std::find(ids.begin(), ids.end(), expected_id) != ids.end());
  if (seen) {
    ++consecutive_hits_;
    last_wrong_id_ = -1;
  } else {
    consecutive_hits_ = 0;
    if (!ids.empty()) {last_wrong_id_ = ids.front();}
  }
  return decide(now_s);
}

Command MissionLogic::onFocusScore(double score, double now_s)
{
  if (state_ != State::INSPECTING) {return Command{};}
  focus_scored_ = true;
  best_focus_ = std::max(best_focus_, score);
  return decide(now_s);
}

void MissionLogic::onMarkerPositionError(int marker_id, double error_m)
{
  if (expectedMarkerId() != marker_id || !std::isfinite(error_m) || error_m < 0.0) {return;}
  position_error_sum_m_ += error_m;
  ++position_error_count_;
}

Command MissionLogic::onTick(double now_s)
{
  if (state_ != State::INSPECTING) {return Command{};}
  if (now_s - arrived_at_s_ > config_.inspect_timeout_s) {
    ResultStatus status;
    if (consecutive_hits_ >= config_.min_detections) {
      // decide() would have settled this if any focus score had come, so sharpness is unproven
      status = ResultStatus::BLURRY;
    } else if (last_wrong_id_ >= 0) {
      status = ResultStatus::WRONG_ID;
    } else {
      status = ResultStatus::MISSING;
    }
    return advance(makeResult(status, now_s));
  }
  return Command{};
}

}  // namespace inspector_mission
