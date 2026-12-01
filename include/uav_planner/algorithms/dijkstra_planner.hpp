#pragma once

#include <string_view>

#include "uav_planner/algorithms/path_planner.hpp"

namespace uav_planner {

/// Uniform-cost Dijkstra path planner (h(n) = 0). Serves as the exact-optimality reference
/// baseline for verifying A* admissibility and measuring node-expansion speedup.
class DijkstraPlanner final : public BestFirstPlanner {
 public:
  [[nodiscard]] std::string_view name() const noexcept override { return "Dijkstra"; }

  [[nodiscard]] PlanResult plan(const GridMap& map,
                                GridPos start,
                                GridPos goal,
                                const PlanConfig& config = {}) const override;
};

}  // namespace uav_planner
