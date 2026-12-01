#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "uav_planner/algorithms/path_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/core/threat_source.hpp"

namespace uav_planner {

/// Represents a hidden mobile SAM / pop-up radar that activates mid-flight once the UAV
/// reaches `trigger_progress_ratio` (in (0, 1)) of its initial planned sortie.
struct PopupThreatEvent {
  double trigger_progress_ratio{0.35};
  ThreatSource threat{};
};

/// Record of an onboard dynamic replanning event triggered during flight.
struct ReplanEventLog {
  std::string threat_id;
  GridPos uav_position{0, 0};
  std::size_t step_index{0};
  std::int64_t replan_runtime_us{0};
  std::size_t replan_nodes_expanded{0};
  bool replan_succeeded{false};
};

/// Complete output of a closed-loop UAV flight simulation with dynamic pop-up threats.
struct SimulationResult {
  PlanStatus status{PlanStatus::Unreachable};
  std::string algorithm_name;
  GridMap final_map{1, 1};                 ///< Tactical map including all activated pop-up threats.
  std::vector<GridPos> requested_waypoints;
  std::vector<GridPos> initial_path;       ///< Pre-flight planned trajectory.
  std::vector<GridPos> flown_path;         ///< Actual executed airborne trajectory.
  std::vector<GridPos> smoothed_flown_path;
  std::vector<ReplanEventLog> replan_events;
  double total_grid_distance{0.0};
  double cumulative_risk{0.0};
  double max_cell_risk{0.0};
  double baseline_risk_without_replan{0.0};  ///< Risk UAV would suffer if it ignored pop-ups.
  double baseline_survive_without_replan_pct{100.0};
  FlightTelemetry telemetry{};
  std::int64_t total_compute_us{0};
  std::size_t total_nodes_expanded{0};

  [[nodiscard]] bool succeeded() const noexcept { return status == PlanStatus::Found; }
};

/// Closed-loop tactical UAV flight simulator supporting step-by-step wind/fuel integration,
/// mid-flight pop-up radar activation, and real-time onboard replanning.
class DynamicMissionSimulator {
 public:
  [[nodiscard]] static SimulationResult simulate(const GridMap& initial_map,
                                                 const std::vector<GridPos>& waypoints,
                                                 const std::vector<PopupThreatEvent>& popup_events,
                                                 const IPathPlanner& planner,
                                                 const PlanConfig& config = {});
};

}  // namespace uav_planner
