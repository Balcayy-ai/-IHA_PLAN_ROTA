#pragma once

#include <string>
#include <utility>
#include <vector>

#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

struct TerminalRenderOptions {
  bool use_color{true};
  bool show_explored{false};
};

/// Renders ANSI-colored ASCII tactical airspaces, mission summaries,
/// algorithm comparison tables, and Pareto risk-sweep tables to strings.
class TerminalVisualizer {
 public:
  [[nodiscard]] static std::string render_map(const GridMap& map,
                                              const std::vector<GridPos>& path,
                                              const std::vector<GridPos>& waypoints,
                                              const std::vector<GridPos>& explored = {},
                                              const TerminalRenderOptions& options = {});

  [[nodiscard]] static std::string render_mission_summary(const MissionResult& mission,
                                                          double risk_weight,
                                                          MovementModel movement);

  [[nodiscard]] static std::string render_comparison_table(const std::vector<PlanResult>& results);

  [[nodiscard]] static std::string render_risk_sweep_table(
      const std::vector<std::pair<double, PlanResult>>& sweep);
};

}  // namespace uav_planner
