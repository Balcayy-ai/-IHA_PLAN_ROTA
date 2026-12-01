#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "uav_planner/core/cell.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/core/threat_source.hpp"

namespace uav_planner {

enum class MovementModel : std::uint8_t {
  FourWay = 0,
  EightWay = 1,
};

struct Neighbor {
  GridPos pos{0, 0};
  double step_distance{1.0};
};

/// 2D tactical grid storing no-fly zones, obstacle clearance buffers, base traversal costs,
/// and superposed continuous threat fields from radar/SAM sources.
class GridMap {
 public:
  GridMap(int width, int height);

  [[nodiscard]] int width() const noexcept { return width_; }
  [[nodiscard]] int height() const noexcept { return height_; }
  [[nodiscard]] std::size_t cell_count() const noexcept { return cells_.size(); }

  [[nodiscard]] bool is_in_bounds(GridPos pos) const noexcept;
  [[nodiscard]] const Cell& at(GridPos pos) const;
  [[nodiscard]] bool is_passable(GridPos pos) const noexcept;
  [[nodiscard]] double base_cost_at(GridPos pos) const noexcept;
  [[nodiscard]] double threat_at(GridPos pos) const noexcept;
  [[nodiscard]] double elevation_at(GridPos pos) const noexcept;
  [[nodiscard]] double min_base_cost() const noexcept { return min_base_cost_; }
  [[nodiscard]] double max_threat() const noexcept { return max_threat_; }
  [[nodiscard]] double max_elevation() const noexcept { return max_elevation_; }

  void set_no_fly(GridPos pos);
  void set_free(GridPos pos);
  void add_no_fly_rect(int x_min, int y_min, int x_max, int y_max);
  void add_no_fly_circle(GridPos center, double radius);

  /// Adds a smooth Gaussian topographic hill/peak. Optionally increases base traversal cost
  /// for climb energy (preserving base_cost >= 1.0) and marks peaks >= ceiling_nfz_m as NFZ.
  void add_elevation_hill(GridPos center,
                          double radius,
                          double peak_elevation_m,
                          double climb_cost_factor = 0.0,
                          double ceiling_nfz_m = 0.0);

  /// Adds a continuous topographic mountain ridge along segment p1 -> p2.
  void add_elevation_ridge(GridPos p1,
                           GridPos p2,
                           double width,
                           double peak_elevation_m,
                           double climb_cost_factor = 0.0,
                           double ceiling_nfz_m = 0.0);

  /// Checks whether radar line-of-sight from `emitter` to `target` is unobstructed by
  /// NoFlyZone terrain ridges (used for realistic radar terrain-masking shadows).
  [[nodiscard]] bool has_radar_line_of_sight(GridPos emitter, GridPos target) const noexcept;

  /// Sets base terrain traversal multiplier for a cell. Must be >= 1.0 to preserve
  /// heuristic admissibility.
  void set_base_cost(GridPos pos, double cost);

  /// Marks passable cells within Euclidean distance `clearance_cells` of any NoFlyZone
  /// cell as impassable SafetyBuffer cells. Does not cascade across existing buffers.
  void inflate_obstacles(int clearance_cells);

  /// Adds a threat source and superposes its continuous field onto cells within its radius.
  void add_threat(ThreatSource threat);

  [[nodiscard]] const std::vector<ThreatSource>& threats() const noexcept { return threats_; }

  /// Zero-allocation hot-path neighbor generator for graph search inner loops.
  /// Returns the number of valid passable neighbors written into `out` (in [0, 8]).
  [[nodiscard]] std::size_t fill_neighbors(GridPos pos,
                                           MovementModel model,
                                           bool prevent_corner_cutting,
                                           std::array<Neighbor, 8>& out) const noexcept;

  /// Ergonomic neighbor query returning valid passable adjacent cells.
  [[nodiscard]] std::vector<Neighbor> neighbors(GridPos pos,
                                                MovementModel model = MovementModel::EightWay,
                                                bool prevent_corner_cutting = true) const;

 private:
  [[nodiscard]] std::size_t index(GridPos pos) const noexcept {
    return static_cast<std::size_t>(pos.y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(pos.x);
  }

  void recompute_min_base_cost() noexcept;

  int width_{0};
  int height_{0};
  double min_base_cost_{1.0};
  double max_threat_{0.0};
  double max_elevation_{0.0};
  std::vector<Cell> cells_;
  std::vector<ThreatSource> threats_;
};

}  // namespace uav_planner
