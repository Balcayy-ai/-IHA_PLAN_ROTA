#include "uav_planner/algorithms/path_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uav_planner {

namespace {
constexpr double kCornerEps = 1e-9;
constexpr double kThreatEps = 1e-9;

[[nodiscard]] bool is_cell_safe(const GridMap& map,
                                GridPos pos,
                                double max_allowed_threat) noexcept {
  return map.is_passable(pos) && map.threat_at(pos) <= max_allowed_threat + kThreatEps;
}
}  // namespace

bool PathSmoother::has_safe_line_of_sight(const GridMap& map,
                                          GridPos a,
                                          GridPos b,
                                          double max_allowed_threat) noexcept {
  if (!is_cell_safe(map, a, max_allowed_threat) || !is_cell_safe(map, b, max_allowed_threat)) {
    return false;
  }
  if (a == b) {
    return true;
  }

  const int dx = b.x - a.x;
  const int dy = b.y - a.y;
  const int step_x = (dx > 0) ? 1 : (dx < 0 ? -1 : 0);
  const int step_y = (dy > 0) ? 1 : (dy < 0 ? -1 : 0);

  constexpr double kInf = std::numeric_limits<double>::infinity();
  const double t_delta_x = (dx != 0) ? (1.0 / std::abs(static_cast<double>(dx))) : kInf;
  const double t_delta_y = (dy != 0) ? (1.0 / std::abs(static_cast<double>(dy))) : kInf;

  double t_max_x = (dx != 0) ? (0.5 * t_delta_x) : kInf;
  double t_max_y = (dy != 0) ? (0.5 * t_delta_y) : kInf;

  int x = a.x;
  int y = a.y;

  // Guard bound against floating-point drift on degenerate inputs.
  const int max_steps = std::abs(dx) + std::abs(dy) + 2;
  for (int iter = 0; iter < max_steps && (x != b.x || y != b.y); ++iter) {
    if (!is_cell_safe(map, {x, y}, max_allowed_threat)) {
      return false;
    }

    if (std::abs(t_max_x - t_max_y) <= kCornerEps) {
      // Exact corner intersection: check both flanking cells to prevent corner cutting.
      if (!is_cell_safe(map, {x + step_x, y}, max_allowed_threat) ||
          !is_cell_safe(map, {x, y + step_y}, max_allowed_threat)) {
        return false;
      }
      x += step_x;
      y += step_y;
      t_max_x += t_delta_x;
      t_max_y += t_delta_y;
    } else if (t_max_x < t_max_y) {
      x += step_x;
      t_max_x += t_delta_x;
    } else {
      y += step_y;
      t_max_y += t_delta_y;
    }
  }

  return (x == b.x && y == b.y) && is_cell_safe(map, b, max_allowed_threat);
}

std::vector<GridPos> PathSmoother::smooth_line_of_sight(const GridMap& map,
                                                        const std::vector<GridPos>& path,
                                                        double risk_tolerance_ratio) {
  if (path.size() <= 2) {
    return path;
  }

  const double safe_ratio =
      (std::isfinite(risk_tolerance_ratio) && risk_tolerance_ratio >= 1.0) ? risk_tolerance_ratio
                                                                           : 1.0;

  std::vector<GridPos> smoothed;
  smoothed.reserve(path.size());
  smoothed.push_back(path.front());

  std::size_t anchor = 0;
  while (anchor + 1 < path.size()) {
    std::size_t farthest = anchor + 1;

    // Scan backwards from the end of the path to find the farthest directly visible waypoint
    // that does not exceed the local subpath's peak threat intensity.
    for (std::size_t candidate = path.size() - 1; candidate > anchor + 1; --candidate) {
      double local_peak_threat = 0.0;
      for (std::size_t k = anchor; k <= candidate; ++k) {
        local_peak_threat = std::max(local_peak_threat, map.threat_at(path[k]));
      }
      const double allowed_threat = local_peak_threat * safe_ratio;
      if (has_safe_line_of_sight(map, path[anchor], path[candidate], allowed_threat)) {
        farthest = candidate;
        break;
      }
    }

    smoothed.push_back(path[farthest]);
    anchor = farthest;
  }

  return smoothed;
}

double PathSmoother::polyline_length(const std::vector<GridPos>& waypoints) noexcept {
  double total = 0.0;
  for (std::size_t i = 1; i < waypoints.size(); ++i) {
    const double dx = static_cast<double>(waypoints[i].x - waypoints[i - 1].x);
    const double dy = static_cast<double>(waypoints[i].y - waypoints[i - 1].y);
    total += std::hypot(dx, dy);
  }
  return total;
}

}  // namespace uav_planner
