#include "uav_planner/core/threat_source.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace uav_planner {

double ThreatSource::evaluate_at(GridPos pos) const noexcept {
  if (radius <= 0.0 || peak_intensity <= 0.0 || !std::isfinite(radius) ||
      !std::isfinite(peak_intensity)) {
    return 0.0;
  }

  const double dx = static_cast<double>(pos.x - center.x);
  const double dy = static_cast<double>(pos.y - center.y);
  const double dist_sq = dx * dx + dy * dy;
  const double radius_sq = radius * radius;

  if (dist_sq > radius_sq) {
    return 0.0;
  }

  switch (falloff) {
    case ThreatFalloff::Gaussian: {
      const double sigma = radius / 2.5;
      return peak_intensity * std::exp(-dist_sq / (2.0 * sigma * sigma));
    }
    case ThreatFalloff::Linear: {
      const double dist = std::sqrt(dist_sq);
      return peak_intensity * std::max(0.0, 1.0 - (dist / radius));
    }
    case ThreatFalloff::InverseSquare: {
      const double dist = std::sqrt(dist_sq);
      const double scaled = (3.0 * dist) / radius;
      return peak_intensity / (1.0 + scaled * scaled);
    }
  }
  return 0.0;
}

std::string_view to_string(ThreatFalloff falloff) noexcept {
  switch (falloff) {
    case ThreatFalloff::Gaussian:
      return "gaussian";
    case ThreatFalloff::Linear:
      return "linear";
    case ThreatFalloff::InverseSquare:
      return "inverse_square";
  }
  return "gaussian";
}

std::optional<ThreatFalloff> parse_threat_falloff(std::string_view text) noexcept {
  std::string lower;
  lower.reserve(text.size());
  for (const char ch : text) {
    lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
  }

  if (lower == "gaussian") {
    return ThreatFalloff::Gaussian;
  }
  if (lower == "linear") {
    return ThreatFalloff::Linear;
  }
  if (lower == "inverse_square" || lower == "inverse-square" || lower == "invsq") {
    return ThreatFalloff::InverseSquare;
  }
  return std::nullopt;
}

}  // namespace uav_planner
