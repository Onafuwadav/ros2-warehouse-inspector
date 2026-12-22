// Delivery state machine: results of driving, picking and placing in, next step out

// Free of ROS so gtest can run whole deliveries in microseconds

// FOLDING comes first, since the robot never drives with its arm stretched out

// TO_SOURCE, PICKING and LEAVING_SOURCE repeat for each source until one has the box

// TO_DESTINATION, PLACING and LEAVING_DESTINATION repeat once to bring the box back
// if it did not fit, or if the robot could not dock at its destination

#ifndef INSPECTOR_MISSION__DELIVERY_LOGIC_HPP_
#define INSPECTOR_MISSION__DELIVERY_LOGIC_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace inspector_mission
{

// Shelf or bay the robot can dock at
struct Station
{
  // ArUco marker on its front
  int marker_id = 0;
  // Way the docked robot faces, in the map
  double heading_rad = 0.0;
};

using Stations = std::map<std::string, Station>;

// docks.yaml -> stations by name
// Throws std::runtime_error if the file is missing, incomplete or repeats a marker id
Stations loadStations(const std::string & path);

// Names of the stations that are shelves, in name order
std::vector<std::string> shelvesOf(const Stations & stations);

enum class DeliveryState
{
  IDLE,
  FOLDING,
  TO_SOURCE,
  PICKING,
  LEAVING_SOURCE,
  TO_DESTINATION,
  PLACING,
  LEAVING_DESTINATION,
  DONE,
};

std::string toString(DeliveryState state);

// Same values as the outcome constants in MoveBox.action
enum class DeliveryOutcome : std::uint8_t
{
  DELIVERED = 0,
  NOT_FOUND = 1,
  PICK_FAILED = 2,
  RETURNED = 3,
  PLACE_FAILED = 4,
  DOCK_FAILED = 5,
  CANCELED = 6,
  ARM_FAILED = 7,
};

// How a pick or place ended, as far as the next step depends on it
// After NOT_FOLDED the arm is still stretched out, with or without the box
enum class PickEnd {PICKED, NOT_FOUND, FAILED, NOT_FOLDED};
enum class PlaceEnd {PLACED, NO_SPACE, FAILED, NOT_FOLDED};

enum class DeliveryStep {FOLD, DOCK, PICK, PLACE, UNDOCK, FINISH};

struct DeliveryCommand
{
  DeliveryStep step = DeliveryStep::FINISH;
  // Where to dock, or where the robot already is
  std::string station;
};

class DeliveryLogic
{
public:
  // sources are looked at in order until one has the box
  // Throws std::invalid_argument if there are none, or if the destination is one of them
  DeliveryCommand start(
    const std::vector<std::string> & sources, const std::string & destination);

  // Each returns the next step, and does nothing but finish after a cancel or out of turn
  DeliveryCommand onFolded(bool ok, const std::string & message);
  DeliveryCommand onDocked(bool ok);
  DeliveryCommand onPicked(PickEnd end, int attempts, const std::string & message);
  DeliveryCommand onPlaced(PlaceEnd end, const std::string & message);
  // The robot may still be at the station if backing out failed, and drives on from there
  DeliveryCommand onUndocked();

  // Takes effect when the step that is running reports its end
  void cancel() {canceled_ = true;}

  DeliveryState state() const {return state_;}
  // Station the robot is at or on its way to
  const std::string & station() const {return station_;}
  // Station the box came from, empty until it is picked
  const std::string & pickedFrom() const {return picked_from_;}
  int pickAttempts() const {return pick_attempts_;}
  // Only meaningful once state() is DONE
  DeliveryOutcome outcome() const {return outcome_;}
  const std::string & message() const {return message_;}

private:
  DeliveryCommand go(DeliveryState state, DeliveryStep step, const std::string & station);
  DeliveryCommand finish(DeliveryOutcome outcome, const std::string & message);
  // Backs out of the station first, then finishes with this outcome
  DeliveryCommand leaveAndFinish(DeliveryOutcome outcome, const std::string & message);
  DeliveryCommand nextSource();
  DeliveryCommand bringBack(const std::string & reason);
  // true if the step that just ended is the one the robot was on and nobody canceled
  bool expects(DeliveryState state) const {return state_ == state && !canceled_;}
  DeliveryCommand stop();

  DeliveryState state_ = DeliveryState::IDLE;
  std::vector<std::string> sources_;
  std::size_t source_index_ = 0;
  std::string destination_;
  std::string station_;
  std::string picked_from_;
  int pick_attempts_ = 0;
  bool returning_ = false;
  std::string return_reason_;
  // A source that could not be reached might have had the box
  std::string unreached_;
  // Set once the outcome is known and only backing out is left
  bool decided_ = false;
  bool canceled_ = false;
  DeliveryOutcome outcome_ = DeliveryOutcome::CANCELED;
  std::string message_;
};

}  // namespace inspector_mission

#endif  // INSPECTOR_MISSION__DELIVERY_LOGIC_HPP_
