#include "uav_planner/algorithms/dijkstra_planner.hpp"

namespace uav_planner {

PlanResult DijkstraPlanner::plan(const GridMap& map,
                                 GridPos start,
                                 GridPos goal,
                                 const PlanConfig& config) const {
  return run_best_first_search(map, start, goal, config, HeuristicType::Zero, 1.0, "Dijkstra");
}

}  // namespace uav_planner
