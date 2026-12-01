#include "uav_planner/algorithms/path_planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "uav_planner/core/cost_model.hpp"

namespace uav_planner {

namespace {

struct OpenEntry {
  double f{0.0};
  double g{0.0};
  GridPos pos{0, 0};
};

/// Strict weak ordering min-heap comparator for std::priority_queue:
///   1. Lower f-score pops first.
///   2. On exact f-score ties, larger g-score (closer to goal) pops first to reduce plateau search.
///   3. Deterministic coordinate tie-breaker.
struct OpenEntryGreater {
  [[nodiscard]] constexpr bool operator()(const OpenEntry& lhs,
                                          const OpenEntry& rhs) const noexcept {
    if (lhs.f != rhs.f) {
      return lhs.f > rhs.f;
    }
    if (lhs.g != rhs.g) {
      return lhs.g < rhs.g;
    }
    return lhs.pos > rhs.pos;
  }
};

constexpr double kEps = 1e-12;

}  // namespace

PlanResult BestFirstPlanner::run_best_first_search(const GridMap& map,
                                                   GridPos start,
                                                   GridPos goal,
                                                   const PlanConfig& config,
                                                   HeuristicType effective_heuristic,
                                                   double effective_weight,
                                                   std::string algorithm_label) const {
  PlanResult result;
  result.algorithm_name = std::move(algorithm_label);

  if (!std::isfinite(config.risk_weight) || config.risk_weight < 0.0 ||
      !std::isfinite(effective_weight) || effective_weight < 1.0) {
    result.status = PlanStatus::InvalidConfig;
    return result;
  }

  if (!map.is_passable(start)) {
    result.status = PlanStatus::InvalidStart;
    return result;
  }
  if (!map.is_passable(goal)) {
    result.status = PlanStatus::InvalidGoal;
    return result;
  }

  const auto start_time = std::chrono::steady_clock::now();

  if (start == goal) {
    result.status = PlanStatus::Found;
    result.path = {start};
    result.total_cost = 0.0;
    result.geometric_distance = 0.0;
    result.cumulative_risk = 0.0;
    result.max_cell_risk = map.threat_at(start);
    result.metrics.nodes_expanded = 1;
    result.metrics.nodes_generated = 1;
    result.metrics.peak_open_set_size = 1;
    if (config.record_explored) {
      result.explored_nodes = {start};
    }
    const auto end_time = std::chrono::steady_clock::now();
    result.metrics.runtime_us =
        std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    return result;
  }

  const CostModel cost_model(config.risk_weight, config.flight_profile);
  const double min_unit = cost_model.min_unit_cost(map);

  std::priority_queue<OpenEntry, std::vector<OpenEntry>, OpenEntryGreater> open_set;
  std::unordered_map<GridPos, double, GridPosHash> g_score;
  std::unordered_map<GridPos, GridPos, GridPosHash> came_from;
  std::unordered_set<GridPos, GridPosHash> closed_set;

  const std::size_t initial_reserve =
      std::min<std::size_t>(map.cell_count(), static_cast<std::size_t>(4096));
  g_score.reserve(initial_reserve);
  came_from.reserve(initial_reserve);
  closed_set.reserve(initial_reserve);

  const double start_h =
      evaluate_heuristic(effective_heuristic, start, goal, min_unit) * effective_weight;
  g_score.emplace(start, 0.0);
  open_set.push(OpenEntry{start_h, 0.0, start});
  result.metrics.nodes_generated = 1;
  result.metrics.peak_open_set_size = 1;

  std::array<Neighbor, 8> neighbor_buf{};

  while (!open_set.empty()) {
    const OpenEntry current = open_set.top();
    open_set.pop();

    // Lazy deletion: skip entries superseded by a cheaper path or already finalized.
    if (closed_set.contains(current.pos)) {
      ++result.metrics.stale_pops;
      continue;
    }
    const auto g_it = g_score.find(current.pos);
    if (g_it == g_score.end() || current.g > g_it->second + kEps) {
      ++result.metrics.stale_pops;
      continue;
    }

    closed_set.insert(current.pos);
    ++result.metrics.nodes_expanded;
    if (config.record_explored) {
      result.explored_nodes.push_back(current.pos);
    }

    if (current.pos == goal) {
      result.status = PlanStatus::Found;
      result.total_cost = current.g;

      // Reconstruct path from goal to start via came_from parent pointers.
      GridPos cursor = goal;
      result.path.push_back(cursor);
      while (cursor != start) {
        cursor = came_from.at(cursor);
        result.path.push_back(cursor);
      }
      std::reverse(result.path.begin(), result.path.end());

      // Compute geometric distance, integrated risk exposure, and peak cell risk along path.
      result.max_cell_risk = map.threat_at(result.path.front());
      for (std::size_t i = 1; i < result.path.size(); ++i) {
        const GridPos prev = result.path[i - 1];
        const GridPos curr = result.path[i];
        const double step_dist =
            std::hypot(static_cast<double>(curr.x - prev.x), static_cast<double>(curr.y - prev.y));
        result.geometric_distance += step_dist;
        result.cumulative_risk += cost_model.step_risk(map, curr, step_dist);
        result.max_cell_risk = std::max(result.max_cell_risk, map.threat_at(curr));
      }

      const auto end_time = std::chrono::steady_clock::now();
      result.metrics.runtime_us =
          std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
      return result;
    }

    const std::size_t neighbor_count = map.fill_neighbors(
        current.pos, config.movement, config.prevent_corner_cutting, neighbor_buf);

    for (std::size_t i = 0; i < neighbor_count; ++i) {
      const Neighbor& nb = neighbor_buf[i];
      if (closed_set.contains(nb.pos)) {
        continue;
      }

      const double tentative_g =
          current.g + cost_model.step_cost(map, current.pos, nb.pos, nb.step_distance);

      const auto nb_it = g_score.find(nb.pos);
      if (nb_it == g_score.end() || tentative_g + kEps < nb_it->second) {
        g_score[nb.pos] = tentative_g;
        came_from[nb.pos] = current.pos;

        const double h =
            evaluate_heuristic(effective_heuristic, nb.pos, goal, min_unit) * effective_weight;
        open_set.push(OpenEntry{tentative_g + h, tentative_g, nb.pos});
        ++result.metrics.nodes_generated;
        if (open_set.size() > result.metrics.peak_open_set_size) {
          result.metrics.peak_open_set_size = open_set.size();
        }
      }
    }
  }

  result.status = PlanStatus::Unreachable;
  const auto end_time = std::chrono::steady_clock::now();
  result.metrics.runtime_us =
      std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
  return result;
}

}  // namespace uav_planner
