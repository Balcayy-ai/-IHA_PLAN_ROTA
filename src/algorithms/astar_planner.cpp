#include "uav_planner/algorithms/astar_planner.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace uav_planner {

PlanResult AStarPlanner::plan(const GridMap& map,
                              GridPos start,
                              GridPos goal,
                              const PlanConfig& config) const {
  std::ostringstream label;
  if (std::isfinite(config.heuristic_weight) && config.heuristic_weight > 1.0 + 1e-9) {
    label << "Weighted A* (w=" << std::fixed << std::setprecision(2) << config.heuristic_weight
          << ", " << to_string(config.heuristic) << ')';
  } else {
    label << "A* (" << to_string(config.heuristic) << ')';
  }

  return run_best_first_search(
      map, start, goal, config, config.heuristic, config.heuristic_weight, label.str());
}

}  // namespace uav_planner
