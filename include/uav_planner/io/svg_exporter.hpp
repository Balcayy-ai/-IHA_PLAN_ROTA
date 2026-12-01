#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/sim/mission_simulator.hpp"

namespace uav_planner {

struct SvgExportOptions {
  int cell_px{18};
  bool show_explored{false};
  bool show_grid_lines{true};
  bool show_threat_rings{true};
  bool show_contours{true};
  std::string title{"UAV Tactical Path Planning"};
  FlightProfile flight_profile{};
};

struct ParetoOverlayItem {
  std::string label;
  double risk_weight{0.0};
  std::string color{"#38bdf8"};
  bool dashed{false};
  PlanResult result{};
  std::vector<GridPos> smoothed_path;
};

/// Zero-dependency pure C++20 STL Ground Control Station (GCS) SVG tactical map renderer.
/// Produces publication-grade topographic maps with elevation contours, radar domes with
/// terrain-masked shadows, km coordinate rulers, compass rose, curved UAV flight trajectories,
/// aircraft symbology, and telemetry HUD cards.
class SvgExporter {
 public:
  [[nodiscard]] static std::string to_svg(const GridMap& map,
                                          const MissionResult& mission,
                                          const SvgExportOptions& options = {});

  [[nodiscard]] static bool write_to_file(const std::string& path,
                                          const GridMap& map,
                                          const MissionResult& mission,
                                          const SvgExportOptions& options = {});

  /// Renders two search results side-by-side (e.g., Dijkstra vs A*) in one GCS tactical SVG.
  [[nodiscard]] static std::string to_comparison_svg(const GridMap& map,
                                                     const PlanResult& left,
                                                     const PlanResult& right,
                                                     GridPos start,
                                                     GridPos goal,
                                                     std::string_view title,
                                                     int cell_px = 14,
                                                     const FlightProfile& profile = {});

  [[nodiscard]] static bool write_comparison_to_file(const std::string& path,
                                                     const GridMap& map,
                                                     const PlanResult& left,
                                                     const PlanResult& right,
                                                     GridPos start,
                                                     GridPos goal,
                                                     std::string_view title,
                                                     int cell_px = 14,
                                                     const FlightProfile& profile = {});

  /// Overlays multiple mission risk profiles (e.g., Fast / Balanced / Stealth) on the same
  /// topographic radar map with a comparative survivability telemetry HUD.
  [[nodiscard]] static std::string to_pareto_svg(const GridMap& map,
                                                 const std::vector<ParetoOverlayItem>& profiles,
                                                 GridPos start,
                                                 GridPos goal,
                                                 std::string_view title,
                                                 int cell_px = 18,
                                                 const FlightProfile& flight_profile = {});

  [[nodiscard]] static bool write_pareto_to_file(const std::string& path,
                                                 const GridMap& map,
                                                 const std::vector<ParetoOverlayItem>& profiles,
                                                 GridPos start,
                                                 GridPos goal,
                                                 std::string_view title,
                                                 int cell_px = 18,
                                                 const FlightProfile& flight_profile = {});

  /// Renders a closed-loop dynamic pop-up threat simulation: pre-flight plan (dashed violet),
  /// mid-flight pop-up detection alert marker, and live replanned evasive trajectory.
  [[nodiscard]] static std::string to_simulation_svg(const SimulationResult& sim,
                                                     std::string_view title,
                                                     int cell_px = 18,
                                                     const FlightProfile& flight_profile = {});

  [[nodiscard]] static bool write_simulation_to_file(const std::string& path,
                                                     const SimulationResult& sim,
                                                     std::string_view title,
                                                     int cell_px = 18,
                                                     const FlightProfile& flight_profile = {});
};

}  // namespace uav_planner
