#pragma once

#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// Encapsulates mission traversal cost balancing geometric distance against radar/threat exposure:
///   step_cost(u -> v) = d(u, v) * (base_cost(v) + risk_weight * threat(v))
/// Because base_cost(v) >= 1.0 and risk_weight * threat(v) >= 0.0, step_cost >= d(u, v) * min_base_cost,
/// preserving A* heuristic admissibility and consistency.
class CostModel {
 public:
  explicit CostModel(double risk_weight = 1.0);

  [[nodiscard]] double risk_weight() const noexcept { return risk_weight_; }

  [[nodiscard]] double step_cost(const GridMap& map,
                                 GridPos from,
                                 GridPos to,
                                 double step_distance) const noexcept;

  [[nodiscard]] double step_risk(const GridMap& map,
                                 GridPos to,
                                 double step_distance) const noexcept;

  [[nodiscard]] double min_unit_cost(const GridMap& map) const noexcept;

 private:
  double risk_weight_{1.0};
};

}  // namespace uav_planner
