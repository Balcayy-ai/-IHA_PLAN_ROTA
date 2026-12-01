#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/sim/mission_simulator.hpp"

namespace uav_planner {

struct MissionScenario {
  std::string name{"Unnamed Tactical Scenario"};
  std::string description;
  GridMap map{1, 1};
  std::vector<GridPos> waypoints;  ///< waypoints.front() = start, waypoints.back() = goal
  std::vector<PopupThreatEvent> popup_threats;
  int obstacle_clearance{0};
  double default_risk_weight{3.0};
  FlightProfile flight_profile{};
};

/// Parses human-readable `.scenario` files describing 2D tactical airspaces,
/// no-fly zones, radar/SAM threats, and mission waypoints.
class ScenarioLoader {
 public:
  [[nodiscard]] static MissionScenario load_from_file(const std::string& path);
  [[nodiscard]] static MissionScenario load_from_string(std::string_view content);
};

}  // namespace uav_planner
