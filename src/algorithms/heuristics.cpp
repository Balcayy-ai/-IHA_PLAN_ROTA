#include "uav_planner/algorithms/heuristics.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace uav_planner {

namespace {
constexpr double kSqrt2 = 1.41421356237309504880;
}  // namespace

double evaluate_heuristic(HeuristicType type,
                          GridPos from,
                          GridPos to,
                          double unit_cost) noexcept {
  const double dx = std::abs(static_cast<double>(to.x - from.x));
  const double dy = std::abs(static_cast<double>(to.y - from.y));

  switch (type) {
    case HeuristicType::Zero:
      return 0.0;
    case HeuristicType::Manhattan:
      return unit_cost * (dx + dy);
    case HeuristicType::Euclidean:
      return unit_cost * std::hypot(dx, dy);
    case HeuristicType::Octile: {
      const double diag = std::min(dx, dy);
      const double straight = (dx + dy) - 2.0 * diag;
      return unit_cost * (straight + kSqrt2 * diag);
    }
  }
  return 0.0;
}

std::string_view to_string(HeuristicType type) noexcept {
  switch (type) {
    case HeuristicType::Zero:
      return "zero";
    case HeuristicType::Manhattan:
      return "manhattan";
    case HeuristicType::Euclidean:
      return "euclidean";
    case HeuristicType::Octile:
      return "octile";
  }
  return "octile";
}

std::optional<HeuristicType> parse_heuristic(std::string_view text) noexcept {
  std::string lower;
  lower.reserve(text.size());
  for (const char ch : text) {
    lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
  }

  if (lower == "zero" || lower == "none") {
    return HeuristicType::Zero;
  }
  if (lower == "manhattan" || lower == "l1") {
    return HeuristicType::Manhattan;
  }
  if (lower == "euclidean" || lower == "l2") {
    return HeuristicType::Euclidean;
  }
  if (lower == "octile" || lower == "diagonal") {
    return HeuristicType::Octile;
  }
  return std::nullopt;
}

}  // namespace uav_planner
