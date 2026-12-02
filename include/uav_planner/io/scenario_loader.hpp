#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/sim/mission_simulator.hpp"

namespace uav_planner {

struct NoFlyRectSpec {
  int x_min{0};
  int y_min{0};
  int x_max{0};
  int y_max{0};
};

struct NoFlyCircleSpec {
  GridPos center{0, 0};
  double radius{0.0};
};

struct ElevationHillSpec {
  GridPos center{0, 0};
  double radius{0.0};
  double peak_m{0.0};
  double climb_cost{0.0};
  double ceiling_nfz_m{0.0};
};

struct ElevationRidgeSpec {
  GridPos p1{0, 0};
  GridPos p2{0, 0};
  double width{0.0};
  double peak_m{0.0};
  double climb_cost{0.0};
  double ceiling_nfz_m{0.0};
};

struct MissionScenario {
  std::string name{"Unnamed Tactical Scenario"};
  std::string description;
  GridMap map{1, 1};
  std::vector<GridPos> waypoints;  ///< waypoints.front() = start, waypoints.back() = goal
  std::vector<PopupThreatEvent> popup_threats;
  std::vector<NoFlyRectSpec> nfz_rects;
  std::vector<NoFlyCircleSpec> nfz_circles;
  std::vector<ElevationHillSpec> elevation_hills;
  std::vector<ElevationRidgeSpec> elevation_ridges;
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
