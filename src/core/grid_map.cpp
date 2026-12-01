#include "uav_planner/core/grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace uav_planner {

namespace {
constexpr double kSqrt2 = 1.41421356237309504880;
}  // namespace

GridMap::GridMap(int width, int height) : width_(width), height_(height) {
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("GridMap dimensions must be strictly positive.");
  }
  cells_.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
}

bool GridMap::is_in_bounds(GridPos pos) const noexcept {
  return pos.x >= 0 && pos.x < width_ && pos.y >= 0 && pos.y < height_;
}

const Cell& GridMap::at(GridPos pos) const {
  if (!is_in_bounds(pos)) {
    throw std::out_of_range("GridPos out of bounds.");
  }
  return cells_[index(pos)];
}

bool GridMap::is_passable(GridPos pos) const noexcept {
  return is_in_bounds(pos) && cells_[index(pos)].is_passable();
}

double GridMap::base_cost_at(GridPos pos) const noexcept {
  if (!is_in_bounds(pos)) {
    return std::numeric_limits<double>::infinity();
  }
  return cells_[index(pos)].base_cost;
}

double GridMap::threat_at(GridPos pos) const noexcept {
  if (!is_in_bounds(pos)) {
    return 0.0;
  }
  return cells_[index(pos)].threat_intensity;
}

double GridMap::elevation_at(GridPos pos) const noexcept {
  if (!is_in_bounds(pos)) {
    return 0.0;
  }
  return cells_[index(pos)].elevation_m;
}

void GridMap::set_no_fly(GridPos pos) {
  if (is_in_bounds(pos)) {
    cells_[index(pos)].type = CellType::NoFlyZone;
  }
}

void GridMap::set_free(GridPos pos) {
  if (is_in_bounds(pos)) {
    cells_[index(pos)].type = CellType::Free;
  }
}

void GridMap::add_no_fly_rect(int x_min, int y_min, int x_max, int y_max) {
  if (x_min > x_max) {
    std::swap(x_min, x_max);
  }
  if (y_min > y_max) {
    std::swap(y_min, y_max);
  }

  const int clamped_x_min = std::max(0, x_min);
  const int clamped_y_min = std::max(0, y_min);
  const int clamped_x_max = std::min(width_ - 1, x_max);
  const int clamped_y_max = std::min(height_ - 1, y_max);

  for (int y = clamped_y_min; y <= clamped_y_max; ++y) {
    for (int x = clamped_x_min; x <= clamped_x_max; ++x) {
      cells_[index({x, y})].type = CellType::NoFlyZone;
    }
  }
}

void GridMap::add_no_fly_circle(GridPos center, double radius) {
  if (radius < 0.0 || !std::isfinite(radius)) {
    throw std::invalid_argument("No-fly circle radius must be finite and non-negative.");
  }

  const int r_ceil = static_cast<int>(std::ceil(radius));
  const int x_min = std::max(0, center.x - r_ceil);
  const int x_max = std::min(width_ - 1, center.x + r_ceil);
  const int y_min = std::max(0, center.y - r_ceil);
  const int y_max = std::min(height_ - 1, center.y + r_ceil);
  const double radius_sq = radius * radius;

  for (int y = y_min; y <= y_max; ++y) {
    const double dy = static_cast<double>(y - center.y);
    for (int x = x_min; x <= x_max; ++x) {
      const double dx = static_cast<double>(x - center.x);
      if (dx * dx + dy * dy <= radius_sq) {
        cells_[index({x, y})].type = CellType::NoFlyZone;
      }
    }
  }
}

void GridMap::add_elevation_hill(GridPos center,
                                 double radius,
                                 double peak_elevation_m,
                                 double climb_cost_factor,
                                 double ceiling_nfz_m) {
  if (!std::isfinite(radius) || radius <= 0.0) {
    throw std::invalid_argument("Elevation hill radius must be finite and positive.");
  }
  if (!std::isfinite(peak_elevation_m) || peak_elevation_m < 0.0) {
    throw std::invalid_argument("peak_elevation_m must be finite and non-negative.");
  }
  if (!std::isfinite(climb_cost_factor) || climb_cost_factor < 0.0) {
    throw std::invalid_argument("climb_cost_factor must be finite and non-negative.");
  }

  const int r_ceil = static_cast<int>(std::ceil(radius * 1.4));
  const int x_min = std::max(0, center.x - r_ceil);
  const int x_max = std::min(width_ - 1, center.x + r_ceil);
  const int y_min = std::max(0, center.y - r_ceil);
  const int y_max = std::min(height_ - 1, center.y + r_ceil);
  const double sigma = radius / 2.2;
  const double two_sigma_sq = 2.0 * sigma * sigma;

  for (int y = y_min; y <= y_max; ++y) {
    const double dy = static_cast<double>(y - center.y);
    for (int x = x_min; x <= x_max; ++x) {
      const double dx = static_cast<double>(x - center.x);
      const double dist_sq = dx * dx + dy * dy;
      const double delta_elev = peak_elevation_m * std::exp(-dist_sq / two_sigma_sq);
      if (delta_elev < 1.0) {
        continue;
      }
      Cell& cell = cells_[index({x, y})];
      cell.elevation_m += delta_elev;
      if (cell.elevation_m > max_elevation_) {
        max_elevation_ = cell.elevation_m;
      }
      if (climb_cost_factor > 0.0) {
        cell.base_cost += climb_cost_factor * (delta_elev / 1000.0);
      }
      if (ceiling_nfz_m > 0.0 && cell.elevation_m >= ceiling_nfz_m) {
        cell.type = CellType::NoFlyZone;
      }
    }
  }
}

void GridMap::add_elevation_ridge(GridPos p1,
                                  GridPos p2,
                                  double width,
                                  double peak_elevation_m,
                                  double climb_cost_factor,
                                  double ceiling_nfz_m) {
  if (!std::isfinite(width) || width <= 0.0) {
    throw std::invalid_argument("Elevation ridge width must be finite and positive.");
  }
  if (!std::isfinite(peak_elevation_m) || peak_elevation_m < 0.0) {
    throw std::invalid_argument("peak_elevation_m must be finite and non-negative.");
  }
  if (!std::isfinite(climb_cost_factor) || climb_cost_factor < 0.0) {
    throw std::invalid_argument("climb_cost_factor must be finite and non-negative.");
  }

  const int pad = static_cast<int>(std::ceil(width * 2.2));
  const int x_min = std::max(0, std::min(p1.x, p2.x) - pad);
  const int x_max = std::min(width_ - 1, std::max(p1.x, p2.x) + pad);
  const int y_min = std::max(0, std::min(p1.y, p2.y) - pad);
  const int y_max = std::min(height_ - 1, std::max(p1.y, p2.y) + pad);

  const double vx = static_cast<double>(p2.x - p1.x);
  const double vy = static_cast<double>(p2.y - p1.y);
  const double len_sq = vx * vx + vy * vy;
  const double sigma = width / 1.8;
  const double two_sigma_sq = 2.0 * sigma * sigma;

  for (int y = y_min; y <= y_max; ++y) {
    for (int x = x_min; x <= x_max; ++x) {
      const double wx = static_cast<double>(x - p1.x);
      const double wy = static_cast<double>(y - p1.y);
      double proj = 0.0;
      if (len_sq > 1e-9) {
        proj = std::clamp((wx * vx + wy * vy) / len_sq, 0.0, 1.0);
      }
      const double closest_x = static_cast<double>(p1.x) + proj * vx;
      const double closest_y = static_cast<double>(p1.y) + proj * vy;
      const double dx = static_cast<double>(x) - closest_x;
      const double dy = static_cast<double>(y) - closest_y;
      const double dist_sq = dx * dx + dy * dy;

      const double delta_elev = peak_elevation_m * std::exp(-dist_sq / two_sigma_sq);
      if (delta_elev < 1.0) {
        continue;
      }
      Cell& cell = cells_[index({x, y})];
      cell.elevation_m += delta_elev;
      if (cell.elevation_m > max_elevation_) {
        max_elevation_ = cell.elevation_m;
      }
      if (climb_cost_factor > 0.0) {
        cell.base_cost += climb_cost_factor * (delta_elev / 1000.0);
      }
      if (ceiling_nfz_m > 0.0 && cell.elevation_m >= ceiling_nfz_m) {
        cell.type = CellType::NoFlyZone;
      }
    }
  }
}

bool GridMap::has_radar_line_of_sight(GridPos emitter, GridPos target) const noexcept {
  if (!is_in_bounds(emitter) || !is_in_bounds(target)) {
    return false;
  }
  if (emitter == target) {
    return true;
  }

  const int dx = target.x - emitter.x;
  const int dy = target.y - emitter.y;
  const int step_x = (dx > 0) ? 1 : (dx < 0 ? -1 : 0);
  const int step_y = (dy > 0) ? 1 : (dy < 0 ? -1 : 0);

  constexpr double kInf = std::numeric_limits<double>::infinity();
  const double t_delta_x = (dx != 0) ? (1.0 / std::abs(static_cast<double>(dx))) : kInf;
  const double t_delta_y = (dy != 0) ? (1.0 / std::abs(static_cast<double>(dy))) : kInf;
  double t_max_x = (dx != 0) ? (0.5 * t_delta_x) : kInf;
  double t_max_y = (dy != 0) ? (0.5 * t_delta_y) : kInf;

  int x = emitter.x;
  int y = emitter.y;
  const int max_steps = std::abs(dx) + std::abs(dy) + 2;

  for (int iter = 0; iter < max_steps && (x != target.x || y != target.y); ++iter) {
    if ((x != emitter.x || y != emitter.y) && cells_[index({x, y})].type == CellType::NoFlyZone) {
      return false;
    }
    if (std::abs(t_max_x - t_max_y) <= 1e-9) {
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
  return true;
}

void GridMap::set_base_cost(GridPos pos, double cost) {
  if (!is_in_bounds(pos)) {
    throw std::out_of_range("GridPos out of bounds.");
  }
  if (!std::isfinite(cost) || cost < 1.0) {
    throw std::invalid_argument("Cell base_cost must be finite and >= 1.0.");
  }
  cells_[index(pos)].base_cost = cost;
  recompute_min_base_cost();
}

void GridMap::inflate_obstacles(int clearance_cells) {
  if (clearance_cells < 0) {
    throw std::invalid_argument("clearance_cells must be non-negative.");
  }
  if (clearance_cells == 0) {
    return;
  }

  std::vector<GridPos> nfz_cells;
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (cells_[index({x, y})].type == CellType::NoFlyZone) {
        nfz_cells.push_back({x, y});
      }
    }
  }

  const int r_sq = clearance_cells * clearance_cells;
  for (const GridPos& nfz : nfz_cells) {
    const int x_min = std::max(0, nfz.x - clearance_cells);
    const int x_max = std::min(width_ - 1, nfz.x + clearance_cells);
    const int y_min = std::max(0, nfz.y - clearance_cells);
    const int y_max = std::min(height_ - 1, nfz.y + clearance_cells);

    for (int y = y_min; y <= y_max; ++y) {
      const int dy = y - nfz.y;
      for (int x = x_min; x <= x_max; ++x) {
        const int dx = x - nfz.x;
        if (dx * dx + dy * dy <= r_sq) {
          Cell& cell = cells_[index({x, y})];
          if (cell.type == CellType::Free) {
            cell.type = CellType::SafetyBuffer;
          }
        }
      }
    }
  }
}

void GridMap::add_threat(ThreatSource threat) {
  if (!std::isfinite(threat.radius) || threat.radius < 0.0) {
    throw std::invalid_argument("Threat radius must be finite and non-negative.");
  }
  if (!std::isfinite(threat.peak_intensity) || threat.peak_intensity < 0.0) {
    throw std::invalid_argument("Threat peak_intensity must be finite and non-negative.");
  }

  const int r_ceil = static_cast<int>(std::ceil(threat.radius));
  const int x_min = std::max(0, threat.center.x - r_ceil);
  const int x_max = std::min(width_ - 1, threat.center.x + r_ceil);
  const int y_min = std::max(0, threat.center.y - r_ceil);
  const int y_max = std::min(height_ - 1, threat.center.y + r_ceil);

  for (int y = y_min; y <= y_max; ++y) {
    for (int x = x_min; x <= x_max; ++x) {
      const double contribution = threat.evaluate_at({x, y});
      if (contribution > 0.0) {
        if (threat.terrain_masked && !has_radar_line_of_sight(threat.center, {x, y})) {
          continue;
        }
        Cell& cell = cells_[index({x, y})];
        cell.threat_intensity += contribution;
        if (cell.threat_intensity > max_threat_) {
          max_threat_ = cell.threat_intensity;
        }
      }
    }
  }

  threats_.push_back(std::move(threat));
}

std::size_t GridMap::fill_neighbors(GridPos pos,
                                    MovementModel model,
                                    bool prevent_corner_cutting,
                                    std::array<Neighbor, 8>& out) const noexcept {
  if (!is_in_bounds(pos)) {
    return 0;
  }

  static constexpr std::array<GridPos, 4> kCardinalOffsets{{
      {1, 0},
      {-1, 0},
      {0, 1},
      {0, -1},
  }};
  static constexpr std::array<GridPos, 4> kDiagonalOffsets{{
      {1, 1},
      {1, -1},
      {-1, 1},
      {-1, -1},
  }};

  std::size_t count = 0;

  for (const GridPos& d : kCardinalOffsets) {
    const GridPos next{pos.x + d.x, pos.y + d.y};
    if (is_passable(next)) {
      out[count++] = Neighbor{next, 1.0};
    }
  }

  if (model == MovementModel::EightWay) {
    for (const GridPos& d : kDiagonalOffsets) {
      const GridPos next{pos.x + d.x, pos.y + d.y};
      if (!is_passable(next)) {
        continue;
      }
      if (prevent_corner_cutting) {
        const GridPos adj_x{pos.x + d.x, pos.y};
        const GridPos adj_y{pos.x, pos.y + d.y};
        if (!is_passable(adj_x) || !is_passable(adj_y)) {
          continue;
        }
      }
      out[count++] = Neighbor{next, kSqrt2};
    }
  }

  return count;
}

std::vector<Neighbor> GridMap::neighbors(GridPos pos,
                                         MovementModel model,
                                         bool prevent_corner_cutting) const {
  std::array<Neighbor, 8> buffer{};
  const std::size_t count = fill_neighbors(pos, model, prevent_corner_cutting, buffer);
  return std::vector<Neighbor>(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(count));
}

void GridMap::recompute_min_base_cost() noexcept {
  double current_min = std::numeric_limits<double>::infinity();
  for (const Cell& cell : cells_) {
    if (cell.base_cost < current_min) {
      current_min = cell.base_cost;
    }
  }
  min_base_cost_ = std::isfinite(current_min) ? current_min : 1.0;
}

}  // namespace uav_planner
