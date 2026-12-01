#include "uav_planner/algorithms/mission_planner.hpp"

#include <algorithm>
#include <utility>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/algorithms/path_smoother.hpp"

namespace uav_planner {

MissionResult MissionPlanner::plan_mission(const GridMap& map,
                                           const std::vector<GridPos>& waypoints,
                                           const IPathPlanner& planner,
                                           const PlanConfig& config,
                                           bool apply_smoothing) {
  MissionResult mission;
  mission.requested_waypoints = waypoints;
  mission.algorithm_name = std::string(planner.name());

  if (waypoints.size() < 2) {
    mission.status = PlanStatus::InvalidConfig;
    return mission;
  }

  mission.legs.reserve(waypoints.size() - 1);

  for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
    PlanResult leg = planner.plan(map, waypoints[i], waypoints[i + 1], config);
    if (i == 0 && !leg.algorithm_name.empty()) {
      mission.algorithm_name = leg.algorithm_name;
    }

    mission.total_metrics.nodes_expanded += leg.metrics.nodes_expanded;
    mission.total_metrics.nodes_generated += leg.metrics.nodes_generated;
    mission.total_metrics.stale_pops += leg.metrics.stale_pops;
    mission.total_metrics.peak_open_set_size =
        std::max(mission.total_metrics.peak_open_set_size, leg.metrics.peak_open_set_size);
    mission.total_metrics.runtime_us += leg.metrics.runtime_us;

    if (!leg.found()) {
      mission.status = leg.status;
      mission.legs.push_back(std::move(leg));
      mission.stitched_path.clear();
      mission.smoothed_path.clear();
      return mission;
    }

    mission.total_cost += leg.total_cost;
    mission.geometric_distance += leg.geometric_distance;
    mission.cumulative_risk += leg.cumulative_risk;
    mission.max_cell_risk = std::max(mission.max_cell_risk, leg.max_cell_risk);

    // Stitch leg path without duplicating the joint waypoint between consecutive legs.
    const std::size_t start_idx = mission.stitched_path.empty() ? 0U : 1U;
    for (std::size_t k = start_idx; k < leg.path.size(); ++k) {
      mission.stitched_path.push_back(leg.path[k]);
    }

    if (apply_smoothing) {
      const std::vector<GridPos> smooth_leg = PathSmoother::smooth_line_of_sight(map, leg.path);
      const std::size_t smooth_start = mission.smoothed_path.empty() ? 0U : 1U;
      for (std::size_t k = smooth_start; k < smooth_leg.size(); ++k) {
        mission.smoothed_path.push_back(smooth_leg[k]);
      }
    }

    mission.legs.push_back(std::move(leg));
  }

  mission.status = PlanStatus::Found;
  mission.smoothed_distance = apply_smoothing
                                  ? PathSmoother::polyline_length(mission.smoothed_path)
                                  : mission.geometric_distance;
  return mission;
}

std::vector<PlanResult> MissionPlanner::compare_algorithms(const GridMap& map,
                                                           GridPos start,
                                                           GridPos goal,
                                                           const PlanConfig& base_config) {
  std::vector<PlanResult> results;
  const DijkstraPlanner dijkstra;
  const AStarPlanner astar;

  // 1. Dijkstra baseline (exact optimal, h = 0)
  PlanConfig cfg = base_config;
  cfg.heuristic = HeuristicType::Zero;
  cfg.heuristic_weight = 1.0;
  results.push_back(dijkstra.plan(map, start, goal, cfg));

  if (base_config.movement == MovementModel::FourWay) {
    // 2. A* (Euclidean)
    cfg.heuristic = HeuristicType::Euclidean;
    cfg.heuristic_weight = 1.0;
    results.push_back(astar.plan(map, start, goal, cfg));

    // 3. A* (Manhattan - exact optimal on 4-way)
    cfg.heuristic = HeuristicType::Manhattan;
    cfg.heuristic_weight = 1.0;
    results.push_back(astar.plan(map, start, goal, cfg));

    // 4. Weighted A* (w = 1.5, Manhattan)
    cfg.heuristic_weight = 1.5;
    results.push_back(astar.plan(map, start, goal, cfg));
  } else {
    // 2. A* (Euclidean)
    cfg.heuristic = HeuristicType::Euclidean;
    cfg.heuristic_weight = 1.0;
    results.push_back(astar.plan(map, start, goal, cfg));

    // 3. A* (Octile - dominant admissible heuristic on 8-way)
    cfg.heuristic = HeuristicType::Octile;
    cfg.heuristic_weight = 1.0;
    results.push_back(astar.plan(map, start, goal, cfg));

    // 4. Weighted A* (w = 1.5, Octile)
    cfg.heuristic_weight = 1.5;
    results.push_back(astar.plan(map, start, goal, cfg));

    // 5. Weighted A* (w = 2.0, Octile)
    cfg.heuristic_weight = 2.0;
    results.push_back(astar.plan(map, start, goal, cfg));
  }

  return results;
}

std::vector<std::pair<double, PlanResult>> MissionPlanner::sweep_risk_weights(
    const GridMap& map,
    GridPos start,
    GridPos goal,
    const IPathPlanner& planner,
    const std::vector<double>& risk_weights,
    const PlanConfig& base_config) {
  std::vector<std::pair<double, PlanResult>> sweep;
  sweep.reserve(risk_weights.size());

  for (const double w : risk_weights) {
    PlanConfig cfg = base_config;
    cfg.risk_weight = w;
    sweep.emplace_back(w, planner.plan(map, start, goal, cfg));
  }
  return sweep;
}

}  // namespace uav_planner
