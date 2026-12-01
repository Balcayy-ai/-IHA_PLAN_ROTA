#include "uav_planner/io/terminal_visualizer.hpp"

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <unordered_set>

namespace uav_planner {

namespace {

constexpr const char* kReset = "\033[0m";
constexpr const char* kBoldGreen = "\033[1;32m";
constexpr const char* kBoldMagenta = "\033[1;35m";
constexpr const char* kBoldYellow = "\033[1;33m";
constexpr const char* kBoldCyan = "\033[1;36m";
constexpr const char* kBoldRed = "\033[1;31m";
constexpr const char* kDarkYellow = "\033[33m";
constexpr const char* kGreen = "\033[32m";
constexpr const char* kOrange = "\033[38;5;208m";
constexpr const char* kRed = "\033[31m";
constexpr const char* kDimGray = "\033[90m";

}  // namespace

std::string TerminalVisualizer::render_map(const GridMap& map,
                                           const std::vector<GridPos>& path,
                                           const std::vector<GridPos>& waypoints,
                                           const std::vector<GridPos>& explored,
                                           const TerminalRenderOptions& options) {
  std::unordered_set<GridPos, GridPosHash> path_set(path.begin(), path.end());
  std::unordered_set<GridPos, GridPosHash> explored_set(explored.begin(), explored.end());
  std::unordered_set<GridPos, GridPosHash> mid_wp_set;
  for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
    mid_wp_set.insert(waypoints[i]);
  }

  const bool has_start = !waypoints.empty();
  const bool has_goal = waypoints.size() >= 2;
  const GridPos start = has_start ? waypoints.front() : GridPos{-1, -1};
  const GridPos goal = has_goal ? waypoints.back() : GridPos{-1, -1};
  const double max_threat = std::max(map.max_threat(), 1e-9);

  auto wrap = [&](const char* color, const char* symbol) -> std::string {
    if (!options.use_color) {
      return std::string(symbol);
    }
    return std::string(color) + symbol + kReset;
  };

  std::ostringstream out;
  out << '+' << std::string(static_cast<std::size_t>(map.width()), '-') << "+\n";

  for (int y = 0; y < map.height(); ++y) {
    out << '|';
    for (int x = 0; x < map.width(); ++x) {
      const GridPos p{x, y};
      if (has_start && p == start) {
        out << wrap(kBoldGreen, "S");
      } else if (has_goal && p == goal) {
        out << wrap(kBoldMagenta, "G");
      } else if (mid_wp_set.contains(p)) {
        out << wrap(kBoldYellow, "W");
      } else if (path_set.contains(p)) {
        out << wrap(kBoldCyan, "*");
      } else {
        const Cell& cell = map.at(p);
        if (cell.type == CellType::NoFlyZone) {
          out << wrap(kBoldRed, "#");
        } else if (cell.type == CellType::SafetyBuffer) {
          out << wrap(kDarkYellow, "=");
        } else if (cell.threat_intensity > 1e-6) {
          const double ratio = cell.threat_intensity / max_threat;
          if (ratio >= 0.75) {
            out << wrap(kRed, "%");
          } else if (ratio >= 0.45) {
            out << wrap(kOrange, "+");
          } else if (ratio >= 0.20) {
            out << wrap(kDarkYellow, ":");
          } else {
            out << wrap(kGreen, ".");
          }
        } else if (options.show_explored && explored_set.contains(p)) {
          out << wrap(kDimGray, "o");
        } else {
          out << ' ';
        }
      }
    }
    out << "|\n";
  }

  out << '+' << std::string(static_cast<std::size_t>(map.width()), '-') << "+\n";
  out << "Legend: " << wrap(kBoldGreen, "S") << "=Start  " << wrap(kBoldMagenta, "G") << "=Goal  "
      << wrap(kBoldYellow, "W") << "=Waypoint  " << wrap(kBoldCyan, "*") << "=Route  "
      << wrap(kBoldRed, "#") << "=NFZ  " << wrap(kDarkYellow, "=") << "=Clearance  "
      << wrap(kGreen, ".") << wrap(kDarkYellow, ":") << wrap(kOrange, "+") << wrap(kRed, "%")
      << "=Radar Threat";
  if (options.show_explored) {
    out << "  " << wrap(kDimGray, "o") << "=Explored";
  }
  out << '\n';
  return out.str();
}

std::string TerminalVisualizer::render_mission_summary(const MissionResult& mission,
                                                       double risk_weight,
                                                       MovementModel movement) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(3);
  out << "=== Mission Plan Summary ===\n";
  out << "  Algorithm        : " << mission.algorithm_name << '\n';
  out << "  Status           : " << to_string(mission.status) << '\n';
  out << "  Movement / RiskW : " << to_string(movement) << " | lambda = " << risk_weight << '\n';
  if (mission.found()) {
    out << "  Total Cost       : " << mission.total_cost << '\n';
    out << "  Grid Distance    : " << mission.geometric_distance << " units ("
        << mission.stitched_path.size() << " cells)\n";
    if (!mission.smoothed_path.empty()) {
      out << "  Smoothed LOS     : " << mission.smoothed_distance << " units ("
          << mission.smoothed_path.size() << " waypoints)\n";
    }
    out << "  Cumulative Risk  : " << mission.cumulative_risk
        << " (Peak cell risk: " << mission.max_cell_risk << ")\n";
  }
  out << "  Nodes Expanded   : " << mission.total_metrics.nodes_expanded
      << " (Generated: " << mission.total_metrics.nodes_generated
      << ", Stale pops: " << mission.total_metrics.stale_pops << ")\n";
  out << "  Peak Open Set    : " << mission.total_metrics.peak_open_set_size << '\n';
  out << "  Runtime          : " << mission.total_metrics.runtime_us << " us\n";
  return out.str();
}

std::string TerminalVisualizer::render_comparison_table(const std::vector<PlanResult>& results) {
  std::ostringstream out;
  out << "\n=== Algorithm Head-to-Head Comparison ===\n";
  out << std::left << std::setw(28) << "Algorithm" << std::right << std::setw(10) << "Status"
      << std::setw(11) << "Cost" << std::setw(9) << "C/C*" << std::setw(10) << "Dist"
      << std::setw(10) << "Risk" << std::setw(10) << "Expanded" << std::setw(10) << "Reduction"
      << std::setw(11) << "Time(us)" << '\n';
  out << std::string(109, '-') << '\n';

  double baseline_cost = 0.0;
  std::size_t baseline_expanded = 0;
  if (!results.empty() && results.front().found()) {
    baseline_cost = results.front().total_cost;
    baseline_expanded = results.front().metrics.nodes_expanded;
  }

  for (const auto& r : results) {
    out << std::left << std::setw(28) << r.algorithm_name << std::right << std::setw(10)
        << to_string(r.status);
    if (r.found()) {
      const double ratio = (baseline_cost > 1e-9) ? (r.total_cost / baseline_cost) : 1.0;
      const double reduction_pct =
          (baseline_expanded > 0)
              ? (100.0 * (1.0 - static_cast<double>(r.metrics.nodes_expanded) /
                                    static_cast<double>(baseline_expanded)))
              : 0.0;
      std::ostringstream red_str;
      red_str << std::fixed << std::setprecision(1) << reduction_pct << '%';

      out << std::fixed << std::setprecision(2) << std::setw(11) << r.total_cost
          << std::setprecision(3) << std::setw(9) << ratio << std::setprecision(2) << std::setw(10)
          << r.geometric_distance << std::setw(10) << r.cumulative_risk << std::setw(10)
          << r.metrics.nodes_expanded << std::setw(10) << red_str.str() << std::setw(11)
          << r.metrics.runtime_us << '\n';
    } else {
      out << std::setw(11) << "-" << std::setw(9) << "-" << std::setw(10) << "-" << std::setw(10)
          << "-" << std::setw(10) << r.metrics.nodes_expanded << std::setw(10) << "-"
          << std::setw(11) << r.metrics.runtime_us << '\n';
    }
  }
  return out.str();
}

std::string TerminalVisualizer::render_risk_sweep_table(
    const std::vector<std::pair<double, PlanResult>>& sweep) {
  std::ostringstream out;
  out << "\n=== Risk Weight (lambda) Pareto Trade-Off Sweep ===\n";
  out << std::left << std::setw(12) << "RiskWeight" << std::right << std::setw(10) << "Status"
      << std::setw(12) << "TotalCost" << std::setw(12) << "Distance" << std::setw(14)
      << "CumulRisk" << std::setw(12) << "PeakRisk" << std::setw(12) << "Expanded" << std::setw(11)
      << "Time(us)" << '\n';
  out << std::string(95, '-') << '\n';

  for (const auto& [weight, r] : sweep) {
    out << std::fixed << std::setprecision(2) << std::left << std::setw(12) << weight << std::right
        << std::setw(10) << to_string(r.status);
    if (r.found()) {
      out << std::setw(12) << r.total_cost << std::setw(12) << r.geometric_distance
          << std::setw(14) << r.cumulative_risk << std::setw(12) << r.max_cell_risk
          << std::setw(12) << r.metrics.nodes_expanded << std::setw(11) << r.metrics.runtime_us
          << '\n';
    } else {
      out << std::setw(12) << "-" << std::setw(12) << "-" << std::setw(14) << "-" << std::setw(12)
          << "-" << std::setw(12) << r.metrics.nodes_expanded << std::setw(11)
          << r.metrics.runtime_us << '\n';
    }
  }
  return out.str();
}

}  // namespace uav_planner
