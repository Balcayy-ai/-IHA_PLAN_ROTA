#pragma once

#include <cstdint>

namespace uav_planner {

enum class CellType : std::uint8_t {
  Free = 0,
  NoFlyZone = 1,
  SafetyBuffer = 2,
};

struct Cell {
  CellType type{CellType::Free};
  double base_cost{1.0};
  double threat_intensity{0.0};
  double elevation_m{0.0};

  [[nodiscard]] constexpr bool is_passable() const noexcept {
    return type == CellType::Free;
  }
};

}  // namespace uav_planner
