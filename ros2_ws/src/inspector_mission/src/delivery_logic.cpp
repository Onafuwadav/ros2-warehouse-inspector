// Delivery state machine and the loader for the stations it moves boxes between

#include "inspector_mission/delivery_logic.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace inspector_mission
{

Stations loadStations(const std::string & path)
{
  // Name only, so logs do not show where the workspace is
  const auto file = std::filesystem::path(path).filename().string();
  Stations stations;
  std::set<int> ids;
  try {
    const YAML::Node docks = YAML::LoadFile(path)["docks"];
    if (!docks || !docks.IsMap() || docks.size() == 0) {
      throw std::runtime_error("no docks in '" + file + "'");
    }
    for (const auto & dock : docks) {
      const auto name = dock.first.as<std::string>();
      const auto pose = dock.second["pose"].as<std::vector<double>>();
      if (pose.size() != 3 || !std::isfinite(pose[2])) {
        throw std::runtime_error(name + " in '" + file + "' has no pose [x, y, heading]");
      }
      const Station station{dock.second["id"].as<int>(), pose[2]};
      if (!stations.emplace(name, station).second || !ids.insert(station.marker_id).second) {
        throw std::runtime_error(name + " or its marker is listed twice in '" + file + "'");
      }
    }
  } catch (const YAML::BadFile &) {
    throw std::runtime_error("cannot open '" + file + "'");
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("bad dock in '" + file + "': " + e.what());
  }
  return stations;
}

std::vector<std::string> shelvesOf(const Stations & stations)
{
  std::vector<std::string> shelves;
  for (const auto & [name, station] : stations) {
    if (name.rfind("shelf_", 0) == 0) {
      shelves.push_back(name);
    }
  }
  return shelves;
}

std::string toString(DeliveryState state)
{
  switch (state) {
    case DeliveryState::IDLE: return "IDLE";
    case DeliveryState::FOLDING: return "FOLDING";
    case DeliveryState::TO_SOURCE: return "TO_SOURCE";
    case DeliveryState::PICKING: return "PICKING";
    case DeliveryState::LEAVING_SOURCE: return "LEAVING_SOURCE";
    case DeliveryState::TO_DESTINATION: return "TO_DESTINATION";
    case DeliveryState::PLACING: return "PLACING";
    case DeliveryState::LEAVING_DESTINATION: return "LEAVING_DESTINATION";
    case DeliveryState::DONE: return "DONE";
  }
  return "UNKNOWN";
}

DeliveryCommand DeliveryLogic::start(
  const std::vector<std::string> & sources, const std::string & destination)
{
  if (sources.empty() || destination.empty()) {
    throw std::invalid_argument("a delivery needs a source and a destination");
  }
  if (std::find(sources.begin(), sources.end(), destination) != sources.end()) {
    throw std::invalid_argument(destination + " is both a source and the destination");
  }
  *this = DeliveryLogic();
  sources_ = sources;
  destination_ = destination;
  return go(DeliveryState::FOLDING, DeliveryStep::FOLD, sources_.front());
}

DeliveryCommand DeliveryLogic::onFolded(bool ok, const std::string & message)
{
  if (!expects(DeliveryState::FOLDING)) {
    return stop();
  }
  return ok ?
         go(DeliveryState::TO_SOURCE, DeliveryStep::DOCK, sources_.front()) :
         finish(DeliveryOutcome::ARM_FAILED, message);
}

DeliveryCommand DeliveryLogic::onDocked(bool ok)
{
  if (expects(DeliveryState::TO_SOURCE)) {
    if (ok) {
      return go(DeliveryState::PICKING, DeliveryStep::PICK, station_);
    }
    unreached_ = station_;
    return nextSource();
  }
  if (expects(DeliveryState::TO_DESTINATION)) {
    if (ok) {
      return go(DeliveryState::PLACING, DeliveryStep::PLACE, station_);
    }
    if (!returning_) {
      return bringBack("could not dock at " + station_);
    }
    return finish(
      DeliveryOutcome::DOCK_FAILED,
      return_reason_ + ", then could not dock at " + station_ + ", the box is in the gripper");
  }
  return stop();
}

DeliveryCommand DeliveryLogic::onPicked(PickEnd end, int attempts, const std::string & message)
{
  // Counted after a cancel as well
  pick_attempts_ += attempts;
  if (end == PickEnd::PICKED) {
    picked_from_ = station_;
  }
  if (state_ == DeliveryState::PICKING && end == PickEnd::NOT_FOLDED) {
    return finish(DeliveryOutcome::ARM_FAILED, message);
  }
  if (state_ == DeliveryState::PICKING && canceled_ && end == PickEnd::FAILED) {
    // The arm may not know whether it holds a box, and then only its message says so
    return finish(DeliveryOutcome::CANCELED, "stopped while picking: " + message);
  }
  if (!expects(DeliveryState::PICKING)) {
    return stop();
  }
  if (end == PickEnd::FAILED) {
    return leaveAndFinish(DeliveryOutcome::PICK_FAILED, message);
  }
  return go(DeliveryState::LEAVING_SOURCE, DeliveryStep::UNDOCK, station_);
}

DeliveryCommand DeliveryLogic::onPlaced(PlaceEnd end, const std::string & message)
{
  if (state_ == DeliveryState::PLACING && end == PlaceEnd::NOT_FOLDED) {
    return finish(DeliveryOutcome::ARM_FAILED, message);
  }
  if (state_ == DeliveryState::PLACING && end == PlaceEnd::PLACED) {
    const auto outcome = returning_ ? DeliveryOutcome::RETURNED : DeliveryOutcome::DELIVERED;
    const auto text = returning_ ? return_reason_ : "delivered to " + station_;
    // A cancel came too late to stop this, but still keeps the robot from driving on
    return canceled_ ? finish(outcome, text) : leaveAndFinish(outcome, text);
  }
  if (state_ == DeliveryState::PLACING && canceled_) {
    // Only the arm knows whether it had let go of the box
    return finish(
      DeliveryOutcome::CANCELED,
      "stopped while placing the box from " + picked_from_ + ": " + message);
  }
  if (!expects(DeliveryState::PLACING)) {
    return stop();
  }
  if (end == PlaceEnd::NO_SPACE && !returning_) {
    returning_ = true;
    return_reason_ = station_ + " is full";
    return go(DeliveryState::LEAVING_DESTINATION, DeliveryStep::UNDOCK, station_);
  }
  return leaveAndFinish(DeliveryOutcome::PLACE_FAILED, message);
}

DeliveryCommand DeliveryLogic::onUndocked()
{
  if (decided_) {
    state_ = DeliveryState::DONE;
    return {DeliveryStep::FINISH, station_};
  }
  if (expects(DeliveryState::LEAVING_SOURCE)) {
    return picked_from_.empty() ?
           nextSource() : go(DeliveryState::TO_DESTINATION, DeliveryStep::DOCK, destination_);
  }
  if (expects(DeliveryState::LEAVING_DESTINATION)) {
    return bringBack(return_reason_);
  }
  return stop();
}

DeliveryCommand DeliveryLogic::go(
  DeliveryState state, DeliveryStep step, const std::string & station)
{
  state_ = state;
  station_ = station;
  return {step, station};
}

DeliveryCommand DeliveryLogic::finish(DeliveryOutcome outcome, const std::string & message)
{
  decided_ = true;
  outcome_ = outcome;
  message_ = message;
  return go(DeliveryState::DONE, DeliveryStep::FINISH, station_);
}

DeliveryCommand DeliveryLogic::leaveAndFinish(
  DeliveryOutcome outcome, const std::string & message)
{
  decided_ = true;
  outcome_ = outcome;
  message_ = message;
  return go(
    state_ == DeliveryState::PICKING ?
    DeliveryState::LEAVING_SOURCE : DeliveryState::LEAVING_DESTINATION,
    DeliveryStep::UNDOCK, station_);
}

DeliveryCommand DeliveryLogic::nextSource()
{
  ++source_index_;
  if (source_index_ < sources_.size()) {
    return go(DeliveryState::TO_SOURCE, DeliveryStep::DOCK, sources_[source_index_]);
  }
  if (!unreached_.empty()) {
    return finish(DeliveryOutcome::DOCK_FAILED, "could not dock at " + unreached_);
  }
  return finish(DeliveryOutcome::NOT_FOUND, "no source has a box of that colour");
}

DeliveryCommand DeliveryLogic::bringBack(const std::string & reason)
{
  returning_ = true;
  return_reason_ = reason;
  return go(DeliveryState::TO_DESTINATION, DeliveryStep::DOCK, picked_from_);
}

DeliveryCommand DeliveryLogic::stop()
{
  if (decided_ || state_ == DeliveryState::IDLE) {
    return {DeliveryStep::FINISH, station_};
  }
  const std::string box =
    picked_from_.empty() ? "" : ", the box from " + picked_from_ + " is in the gripper";
  return finish(DeliveryOutcome::CANCELED, "canceled" + box);
}

}  // namespace inspector_mission
