#pragma once

#include <vector>

#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// Post-processing any-angle trajectory simplifier using Supercover DDA line-of-sight
/// checks so smoothed UAV waypoints never clip no-fly corners or enter higher-threat zones.
class PathSmoother {
 public:
  /// Returns true iff every grid cell intersected by the continuous segment from cell center
  /// `a` to cell center `b` (including exact grid-corner flank cells) is passable and has
  /// threat intensity <= `max_allowed_threat`.
  [[nodiscard]] static bool has_safe_line_of_sight(const GridMap& map,
                                                   GridPos a,
                                                   GridPos b,
                                                   double max_allowed_threat) noexcept;

  /// Performs threat-aware greedy string-pulling on a grid path, removing redundant
  /// intermediate grid steps while strictly preserving obstacle clearance and never
  /// increasing local peak threat exposure beyond `risk_tolerance_ratio`.
  [[nodiscard]] static std::vector<GridPos> smooth_line_of_sight(
      const GridMap& map,
      const std::vector<GridPos>& path,
      double risk_tolerance_ratio = 1.05);

  /// Computes total Euclidean length of a waypoint polyline.
  [[nodiscard]] static double polyline_length(const std::vector<GridPos>& waypoints) noexcept;
};

}  // namespace uav_planner
