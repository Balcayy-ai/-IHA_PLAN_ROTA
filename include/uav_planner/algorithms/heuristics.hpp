#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

enum class HeuristicType : std::uint8_t {
  Zero = 0,       ///< Reduces A* to Dijkstra's uniform-cost search.
  Manhattan = 1,  ///< L1 distance; exact lower bound for 4-way movement.
  Euclidean = 2,  ///< L2 distance; admissible for both 4-way and 8-way movement.
  Octile = 3,     ///< Exact shortest-path lower bound for 8-way grids (1 and sqrt(2) steps).
};

/// Evaluates lower-bound distance heuristic scaled by `unit_cost` (>= 1.0).
[[nodiscard]] double evaluate_heuristic(HeuristicType type,
                                        GridPos from,
                                        GridPos to,
                                        double unit_cost = 1.0) noexcept;

/// Returns true iff `type` is guaranteed never to overestimate shortest geometric distance
/// under `model` (assuming unit_cost <= min edge cost per unit length).
[[nodiscard]] constexpr bool is_admissible_for(HeuristicType type, MovementModel model) noexcept {
  if (type == HeuristicType::Manhattan && model == MovementModel::EightWay) {
    return false;
  }
  return true;
}

[[nodiscard]] std::string_view to_string(HeuristicType type) noexcept;
[[nodiscard]] std::optional<HeuristicType> parse_heuristic(std::string_view text) noexcept;

}  // namespace uav_planner
