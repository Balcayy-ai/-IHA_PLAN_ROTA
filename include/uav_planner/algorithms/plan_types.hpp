#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "uav_planner/algorithms/heuristics.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

enum class PlanStatus : std::uint8_t {
  Found = 0,
  Unreachable = 1,
  InvalidStart = 2,
  InvalidGoal = 3,
  InvalidConfig = 4,
};

struct PlanConfig {
  MovementModel movement{MovementModel::EightWay};
  HeuristicType heuristic{HeuristicType::Octile};
  double risk_weight{2.5};
  double heuristic_weight{1.0};  ///< 1.0 = optimal A*, > 1.0 = bounded-suboptimal Weighted A*.
  bool prevent_corner_cutting{true};
  bool record_explored{false};
  FlightProfile flight_profile{};
};

struct SearchMetrics {
  std::size_t nodes_expanded{0};
  std::size_t nodes_generated{0};
  std::size_t stale_pops{0};
  std::size_t peak_open_set_size{0};
  std::int64_t runtime_us{0};
};

struct PlanResult {
  PlanStatus status{PlanStatus::Unreachable};
  std::string algorithm_name;
  std::vector<GridPos> path;
  std::vector<GridPos> explored_nodes;
  double total_cost{0.0};
  double geometric_distance{0.0};
  double cumulative_risk{0.0};
  double max_cell_risk{0.0};
  SearchMetrics metrics{};

  [[nodiscard]] bool found() const noexcept { return status == PlanStatus::Found; }
};

[[nodiscard]] inline std::string_view to_string(PlanStatus status) noexcept {
  switch (status) {
    case PlanStatus::Found:
      return "Found";
    case PlanStatus::Unreachable:
      return "Unreachable";
    case PlanStatus::InvalidStart:
      return "InvalidStart";
    case PlanStatus::InvalidGoal:
      return "InvalidGoal";
    case PlanStatus::InvalidConfig:
      return "InvalidConfig";
  }
  return "Unknown";
}

[[nodiscard]] inline std::string_view to_string(MovementModel model) noexcept {
  switch (model) {
    case MovementModel::FourWay:
      return "4-way";
    case MovementModel::EightWay:
      return "8-way";
  }
  return "8-way";
}

[[nodiscard]] inline std::optional<MovementModel> parse_movement_model(
    std::string_view text) noexcept {
  if (text == "4" || text == "4-way" || text == "4way" || text == "four") {
    return MovementModel::FourWay;
  }
  if (text == "8" || text == "8-way" || text == "8way" || text == "eight") {
    return MovementModel::EightWay;
  }
  return std::nullopt;
}

}  // namespace uav_planner
