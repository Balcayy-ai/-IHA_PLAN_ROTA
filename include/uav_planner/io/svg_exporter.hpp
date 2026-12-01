#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

struct SvgExportOptions {
  int cell_px{18};
  bool show_explored{true};
  bool show_grid_lines{true};
  bool show_threat_rings{true};
  std::string title{"UAV Tactical Path Planning"};
};

/// Zero-dependency pure C++20 STL SVG tactical map renderer.
/// Produces publication-grade dark radar-scope SVGs with threat heatmaps, hatched NFZs,
/// search-frontier overlays, and smoothed UAV trajectories.
class SvgExporter {
 public:
  [[nodiscard]] static std::string to_svg(const GridMap& map,
                                          const MissionResult& mission,
                                          const SvgExportOptions& options = {});

  [[nodiscard]] static bool write_to_file(const std::string& path,
                                          const GridMap& map,
                                          const MissionResult& mission,
                                          const SvgExportOptions& options = {});

  /// Renders two search results side-by-side (e.g., Dijkstra vs A*) in one SVG graphic
  /// to visually highlight node-expansion pruning with identical optimal path cost.
  [[nodiscard]] static std::string to_comparison_svg(const GridMap& map,
                                                     const PlanResult& left,
                                                     const PlanResult& right,
                                                     GridPos start,
                                                     GridPos goal,
                                                     std::string_view title,
                                                     int cell_px = 14);

  [[nodiscard]] static bool write_comparison_to_file(const std::string& path,
                                                     const GridMap& map,
                                                     const PlanResult& left,
                                                     const PlanResult& right,
                                                     GridPos start,
                                                     GridPos goal,
                                                     std::string_view title,
                                                     int cell_px = 14);
};

}  // namespace uav_planner
