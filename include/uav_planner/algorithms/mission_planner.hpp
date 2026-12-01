#pragma once

#include <string>
#include <utility>
#include <vector>

#include "uav_planner/algorithms/path_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

struct MissionResult {
  PlanStatus status{PlanStatus::Unreachable};
  std::string algorithm_name;
  std::vector<GridPos> requested_waypoints;
  std::vector<PlanResult> legs;
  std::vector<GridPos> stitched_path;
  std::vector<GridPos> smoothed_path;
  double total_cost{0.0};
  double geometric_distance{0.0};
  double smoothed_distance{0.0};
  double cumulative_risk{0.0};
  double max_cell_risk{0.0};
  SearchMetrics total_metrics{};

  [[nodiscard]] bool found() const noexcept { return status == PlanStatus::Found; }
};

/// High-level mission orchestrator supporting multi-waypoint ISR sorties,
/// algorithm head-to-head comparisons, and risk-weight Pareto sweeps.
class MissionPlanner {
 public:
  [[nodiscard]] static MissionResult plan_mission(const GridMap& map,
                                                  const std::vector<GridPos>& waypoints,
                                                  const IPathPlanner& planner,
                                                  const PlanConfig& config = {},
                                                  bool apply_smoothing = false);

  /// Runs Dijkstra, A* (admissible heuristics), and Weighted A* side-by-side on the same problem.
  [[nodiscard]] static std::vector<PlanResult> compare_algorithms(const GridMap& map,
                                                                  GridPos start,
                                                                  GridPos goal,
                                                                  const PlanConfig& base_config = {});

  /// Sweeps `risk_weight` values to trace the Pareto frontier between route distance and exposure.
  [[nodiscard]] static std::vector<std::pair<double, PlanResult>> sweep_risk_weights(
      const GridMap& map,
      GridPos start,
      GridPos goal,
      const IPathPlanner& planner,
      const std::vector<double>& risk_weights,
      const PlanConfig& base_config = {});
};

}  // namespace uav_planner
