#pragma once

#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// Encapsulates mission traversal cost balancing geometric distance, anisotropic wind energy,
/// terrain climb cost, and radar/threat exposure:
///   step_cost(u -> v) = d(u, v) * (base_cost(v) * k_wind(u -> v) + risk_weight * threat(v))
/// Because base_cost(v) >= 1.0, k_wind >= 1.0, and risk_weight * threat(v) >= 0.0,
/// step_cost >= d(u, v) * min_base_cost, strictly preserving A* heuristic admissibility.
class CostModel {
 public:
  explicit CostModel(double risk_weight = 1.0, FlightProfile flight_profile = {});

  [[nodiscard]] double risk_weight() const noexcept { return risk_weight_; }
  [[nodiscard]] const FlightProfile& flight_profile() const noexcept { return flight_profile_; }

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
  FlightProfile flight_profile_{};
};

}  // namespace uav_planner
