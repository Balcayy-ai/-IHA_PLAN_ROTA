#pragma once

#include <string>
#include <string_view>

#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// Strategy interface for 2D grid path planning algorithms.
class IPathPlanner {
 public:
  virtual ~IPathPlanner() = default;

  [[nodiscard]] virtual std::string_view name() const noexcept = 0;

  [[nodiscard]] virtual PlanResult plan(const GridMap& map,
                                        GridPos start,
                                        GridPos goal,
                                        const PlanConfig& config = {}) const = 0;
};

/// Shared best-first search engine built on STL std::priority_queue (min-heap with lazy
/// deletion) and std::unordered_map / std::unordered_set with GridPosHash.
class BestFirstPlanner : public IPathPlanner {
 protected:
  [[nodiscard]] PlanResult run_best_first_search(const GridMap& map,
                                                 GridPos start,
                                                 GridPos goal,
                                                 const PlanConfig& config,
                                                 HeuristicType effective_heuristic,
                                                 double effective_weight,
                                                 std::string algorithm_label) const;
};

}  // namespace uav_planner
