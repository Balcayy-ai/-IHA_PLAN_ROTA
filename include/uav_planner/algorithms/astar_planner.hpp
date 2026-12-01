#pragma once

#include <string_view>

#include "uav_planner/algorithms/path_planner.hpp"

namespace uav_planner {

/// A* (and bounded-suboptimal Weighted A* when config.heuristic_weight > 1.0) path planner.
class AStarPlanner final : public BestFirstPlanner {
 public:
  [[nodiscard]] std::string_view name() const noexcept override { return "A*"; }

  [[nodiscard]] PlanResult plan(const GridMap& map,
                                GridPos start,
                                GridPos goal,
                                const PlanConfig& config = {}) const override;
};

}  // namespace uav_planner
