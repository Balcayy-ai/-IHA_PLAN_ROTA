#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

enum class ThreatFalloff : std::uint8_t {
  Gaussian = 0,
  Linear = 1,
  InverseSquare = 2,
};

/// Represents a localized radar, SAM envelope, or electronic warfare threat emitter.
struct ThreatSource {
  std::string id{"THREAT"};
  GridPos center{0, 0};
  double radius{0.0};
  double peak_intensity{0.0};
  ThreatFalloff falloff{ThreatFalloff::Gaussian};
  bool terrain_masked{false};  ///< If true, NoFlyZone terrain ridges occlude radar LOS (shadowing).

  /// Evaluates non-negative threat intensity contributed at `pos`.
  /// Returns 0.0 when outside `radius` or if `radius <= 0` / `peak_intensity <= 0`.
  [[nodiscard]] double evaluate_at(GridPos pos) const noexcept;
};

[[nodiscard]] std::string_view to_string(ThreatFalloff falloff) noexcept;
[[nodiscard]] std::optional<ThreatFalloff> parse_threat_falloff(std::string_view text) noexcept;

}  // namespace uav_planner
