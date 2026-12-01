#include "uav_planner/io/svg_exporter.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unordered_set>

namespace uav_planner {

namespace {

std::string xml_escape(std::string_view input) {
  std::string out;
  out.reserve(input.size());
  for (const char ch : input) {
    switch (ch) {
      case '&':
        out += "&amp;";
        break;
      case '<':
        out += "&lt;";
        break;
      case '>':
        out += "&gt;";
        break;
      case '"':
        out += "&quot;";
        break;
      case '\'':
        out += "&apos;";
        break;
      default:
        out.push_back(ch);
        break;
    }
  }
  return out;
}

std::string threat_rgba(double normalized) {
  const double t = std::clamp(normalized, 0.0, 1.0);
  int r = 0;
  int g = 0;
  int b = 0;
  if (t < 0.5) {
    const double u = t * 2.0;
    r = static_cast<int>(std::round(234.0 * u + 34.0 * (1.0 - u)));
    g = static_cast<int>(std::round(179.0 * u + 197.0 * (1.0 - u)));
    b = static_cast<int>(std::round(8.0 * u + 94.0 * (1.0 - u)));
  } else {
    const double u = (t - 0.5) * 2.0;
    r = static_cast<int>(std::round(239.0 * u + 234.0 * (1.0 - u)));
    g = static_cast<int>(std::round(68.0 * u + 179.0 * (1.0 - u)));
    b = static_cast<int>(std::round(68.0 * u + 8.0 * (1.0 - u)));
  }
  const double alpha = 0.14 + 0.56 * t;
  std::ostringstream oss;
  oss << "rgba(" << r << ',' << g << ',' << b << ',' << std::fixed << std::setprecision(2) << alpha
      << ')';
  return oss.str();
}

void write_svg_defs(std::ostringstream& svg) {
  svg << "  <defs>\n"
      << "    <pattern id=\"nfzHatch\" width=\"8\" height=\"8\" patternUnits=\"userSpaceOnUse\" "
         "patternTransform=\"rotate(45)\">\n"
      << "      <rect width=\"8\" height=\"8\" fill=\"#2a121b\"/>\n"
      << "      <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"8\" stroke=\"#f43f5e\" stroke-width=\"2\" "
         "stroke-opacity=\"0.65\"/>\n"
      << "    </pattern>\n"
      << "    <filter id=\"routeGlow\" x=\"-20%\" y=\"-20%\" width=\"140%\" height=\"140%\">\n"
      << "      <feGaussianBlur stdDeviation=\"2.2\" result=\"blur\"/>\n"
      << "      <feMerge>\n"
      << "        <feMergeNode in=\"blur\"/>\n"
      << "        <feMergeNode in=\"SourceGraphic\"/>\n"
      << "      </feMerge>\n"
      << "    </filter>\n"
      << "  </defs>\n";
}

void render_map_panel(std::ostringstream& svg,
                      const GridMap& map,
                      const std::vector<GridPos>& path,
                      const std::vector<GridPos>& smoothed_path,
                      const std::vector<GridPos>& waypoints,
                      const std::vector<GridPos>& explored,
                      int origin_x,
                      int origin_y,
                      int cell_px,
                      bool show_explored,
                      bool show_grid_lines,
                      bool show_threat_rings) {
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const double max_threat = std::max(map.max_threat(), 1e-9);

  svg << "  <g transform=\"translate(" << origin_x << ',' << origin_y << ")\">\n";
  svg << "    <rect x=\"0\" y=\"0\" width=\"" << map_w << "\" height=\"" << map_h
      << "\" fill=\"#0f172a\" stroke=\"#334155\" stroke-width=\"1.5\" rx=\"4\"/>\n";

  // 1. Explored frontier cells
  if (show_explored && !explored.empty()) {
    svg << "    <g fill=\"#38bdf8\" fill-opacity=\"0.16\">\n";
    for (const GridPos& p : explored) {
      svg << "      <rect x=\"" << (p.x * cell_px) << "\" y=\"" << (p.y * cell_px) << "\" width=\""
          << cell_px << "\" height=\"" << cell_px << "\"/>\n";
    }
    svg << "    </g>\n";
  }

  // 2. Threat heatmap, safety buffers, and no-fly zones
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      const Cell& cell = map.at({x, y});
      const int px = x * cell_px;
      const int py = y * cell_px;
      if (cell.type == CellType::NoFlyZone) {
        svg << "    <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px
            << "\" fill=\"url(#nfzHatch)\" stroke=\"#fb7185\" stroke-width=\"0.4\" "
               "stroke-opacity=\"0.45\"/>\n";
      } else if (cell.type == CellType::SafetyBuffer) {
        svg << "    <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px
            << "\" fill=\"#f59e0b\" fill-opacity=\"0.18\" stroke=\"#f59e0b\" "
               "stroke-opacity=\"0.3\" stroke-width=\"0.4\"/>\n";
      } else if (cell.threat_intensity > 1e-6) {
        svg << "    <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px << "\" fill=\""
            << threat_rgba(cell.threat_intensity / max_threat) << "\"/>\n";
      }
    }
  }

  // 3. Subtle grid lines
  if (show_grid_lines && cell_px >= 8) {
    svg << "    <g stroke=\"#1e293b\" stroke-width=\"0.6\">\n";
    for (int x = 1; x < map.width(); ++x) {
      svg << "      <line x1=\"" << (x * cell_px) << "\" y1=\"0\" x2=\"" << (x * cell_px)
          << "\" y2=\"" << map_h << "\"/>\n";
    }
    for (int y = 1; y < map.height(); ++y) {
      svg << "      <line x1=\"0\" y1=\"" << (y * cell_px) << "\" x2=\"" << map_w << "\" y2=\""
          << (y * cell_px) << "\"/>\n";
    }
    svg << "    </g>\n";
  }

  // 4. Radar coverage rings and emitter tags
  if (show_threat_rings) {
    for (const ThreatSource& t : map.threats()) {
      const double cx = (static_cast<double>(t.center.x) + 0.5) * static_cast<double>(cell_px);
      const double cy = (static_cast<double>(t.center.y) + 0.5) * static_cast<double>(cell_px);
      const double r_px = t.radius * static_cast<double>(cell_px);
      svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << cx << "\" cy=\"" << cy
          << "\" r=\"" << r_px
          << "\" fill=\"none\" stroke=\"#f87171\" stroke-width=\"1.1\" stroke-dasharray=\"5 4\" "
             "stroke-opacity=\"0.75\"/>\n";
      svg << "    <circle cx=\"" << cx << "\" cy=\"" << cy
          << "\" r=\"3.2\" fill=\"#ef4444\" stroke=\"#fecaca\" stroke-width=\"1\"/>\n";
      svg << "    <text x=\"" << (cx + 5.0) << "\" y=\"" << (cy - 5.0)
          << "\" fill=\"#fecaca\" font-family=\"monospace\" font-size=\"10\" "
             "font-weight=\"bold\">"
          << xml_escape(t.id) << "</text>\n";
    }
  }

  // 5. Primary A* / Dijkstra grid path
  if (path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"#38bdf8\" stroke-width=\""
        << std::max(2.0, static_cast<double>(cell_px) * 0.22)
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\" filter=\"url(#routeGlow)\" "
           "points=\"";
    for (std::size_t i = 0; i < path.size(); ++i) {
      const double px = (static_cast<double>(path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py = (static_cast<double>(path[i].y) + 0.5) * static_cast<double>(cell_px);
      if (i > 0) {
        svg << ' ';
      }
      svg << std::fixed << std::setprecision(1) << px << ',' << py;
    }
    svg << "\"/>\n";
  }

  // 6. Optional smoothed LOS path
  if (smoothed_path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"#fbbf24\" stroke-width=\""
        << std::max(1.8, static_cast<double>(cell_px) * 0.16)
        << "\" stroke-dasharray=\"6 3\" stroke-linecap=\"round\" stroke-linejoin=\"round\" "
           "points=\"";
    for (std::size_t i = 0; i < smoothed_path.size(); ++i) {
      const double px =
          (static_cast<double>(smoothed_path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py =
          (static_cast<double>(smoothed_path[i].y) + 0.5) * static_cast<double>(cell_px);
      if (i > 0) {
        svg << ' ';
      }
      svg << std::fixed << std::setprecision(1) << px << ',' << py;
    }
    svg << "\"/>\n";
  }

  // 7. Waypoint markers (Start, Intermediate ISR Waypoints, Goal)
  const double marker_r = std::max(5.5, static_cast<double>(cell_px) * 0.42);
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const double cx = (static_cast<double>(waypoints[i].x) + 0.5) * static_cast<double>(cell_px);
    const double cy = (static_cast<double>(waypoints[i].y) + 0.5) * static_cast<double>(cell_px);
    const char* fill = "#facc15";
    std::string label = "W" + std::to_string(i);
    if (i == 0) {
      fill = "#22c55e";
      label = "S";
    } else if (i + 1 == waypoints.size()) {
      fill = "#e879f9";
      label = "G";
    }
    svg << "    <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << marker_r << "\" fill=\""
        << fill << "\" stroke=\"#020617\" stroke-width=\"1.5\"/>\n";
    svg << "    <text x=\"" << cx << "\" y=\"" << (cy + 3.5)
        << "\" text-anchor=\"middle\" fill=\"#020617\" font-family=\"monospace\" "
           "font-size=\"9.5\" font-weight=\"bold\">"
        << label << "</text>\n";
  }

  svg << "  </g>\n";
}

bool write_string_file(const std::string& path, const std::string& data) {
  const std::filesystem::path fs_path(path);
  if (fs_path.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(fs_path.parent_path(), ec);
  }
  std::ofstream out(path);
  if (!out.is_open()) {
    return false;
  }
  out << data;
  return out.good();
}

}  // namespace

std::string SvgExporter::to_svg(const GridMap& map,
                                const MissionResult& mission,
                                const SvgExportOptions& options) {
  const int cell_px = std::max(6, options.cell_px);
  const int margin = 20;
  const int header_h = 56;
  const int footer_h = 46;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(640, map_w + 2 * margin);
  const int total_h = header_h + map_h + footer_h + margin;
  const int map_origin_x = (total_w - map_w) / 2;

  std::vector<GridPos> all_explored;
  if (options.show_explored) {
    for (const auto& leg : mission.legs) {
      all_explored.insert(all_explored.end(), leg.explored_nodes.begin(), leg.explored_nodes.end());
    }
  }

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);

  // Canvas background
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"#020617\"/>\n";

  // Header
  svg << "  <text x=\"" << margin
      << "\" y=\"26\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, sans-serif\" "
         "font-size=\"16\" font-weight=\"700\">"
      << xml_escape(options.title) << "</text>\n";

  std::ostringstream subtitle;
  subtitle << std::fixed << std::setprecision(2) << mission.algorithm_name
           << " | Status: " << to_string(mission.status);
  if (mission.found()) {
    subtitle << " | Cost: " << mission.total_cost << " | Dist: " << mission.geometric_distance
             << " | Risk: " << mission.cumulative_risk
             << " | Expanded: " << mission.total_metrics.nodes_expanded << " | "
             << mission.total_metrics.runtime_us << " us";
  }
  svg << "  <text x=\"" << margin
      << "\" y=\"44\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"11.5\">"
      << xml_escape(subtitle.str()) << "</text>\n";

  render_map_panel(svg, map, mission.stitched_path, mission.smoothed_path,
                   mission.requested_waypoints, all_explored, map_origin_x, header_h, cell_px,
                   options.show_explored, options.show_grid_lines, options.show_threat_rings);

  // Footer legend
  const int ly = header_h + map_h + 26;
  svg << "  <g font-family=\"monospace\" font-size=\"11\" fill=\"#cbd5e1\">\n"
      << "    <rect x=\"" << margin << "\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"url(#nfzHatch)\" stroke=\"#fb7185\"/>\n"
      << "    <text x=\"" << (margin + 18) << "\" y=\"" << ly << "\">No-Fly Zone</text>\n"
      << "    <rect x=\"" << (margin + 115) << "\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"#ef4444\" fill-opacity=\"0.65\"/>\n"
      << "    <text x=\"" << (margin + 133) << "\" y=\"" << ly << "\">Radar Threat Field</text>\n"
      << "    <line x1=\"" << (margin + 272) << "\" y1=\"" << (ly - 4) << "\" x2=\""
      << (margin + 294) << "\" y2=\"" << (ly - 4) << "\" stroke=\"#38bdf8\" stroke-width=\"3\"/>\n"
      << "    <text x=\"" << (margin + 300) << "\" y=\"" << ly << "\">Optimal Grid Route</text>\n";
  if (!mission.smoothed_path.empty()) {
    svg << "    <line x1=\"" << (margin + 440) << "\" y1=\"" << (ly - 4) << "\" x2=\""
        << (margin + 462) << "\" y2=\"" << (ly - 4)
        << "\" stroke=\"#fbbf24\" stroke-width=\"2.5\" stroke-dasharray=\"5 3\"/>\n"
        << "    <text x=\"" << (margin + 468) << "\" y=\"" << ly << "\">Smoothed LOS</text>\n";
  } else if (options.show_explored) {
    svg << "    <rect x=\"" << (margin + 440) << "\" y=\"" << (ly - 10)
        << "\" width=\"12\" height=\"12\" fill=\"#38bdf8\" fill-opacity=\"0.28\"/>\n"
        << "    <text x=\"" << (margin + 458) << "\" y=\"" << ly << "\">Explored Nodes</text>\n";
  }
  svg << "  </g>\n";
  svg << "</svg>\n";
  return svg.str();
}

bool SvgExporter::write_to_file(const std::string& path,
                                const GridMap& map,
                                const MissionResult& mission,
                                const SvgExportOptions& options) {
  return write_string_file(path, to_svg(map, mission, options));
}

std::string SvgExporter::to_comparison_svg(const GridMap& map,
                                           const PlanResult& left,
                                           const PlanResult& right,
                                           GridPos start,
                                           GridPos goal,
                                           std::string_view title,
                                           int cell_px) {
  cell_px = std::max(6, cell_px);
  const int margin = 20;
  const int gap = 24;
  const int header_h = 74;
  const int footer_h = 44;
  const int panel_w = map.width() * cell_px;
  const int panel_h = map.height() * cell_px;
  const int total_w = 2 * panel_w + gap + 2 * margin;
  const int total_h = header_h + panel_h + footer_h + margin;

  const std::vector<GridPos> waypoints{start, goal};
  const std::vector<GridPos> empty_smooth;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"#020617\"/>\n";

  // Main title
  svg << "  <text x=\"" << margin
      << "\" y=\"28\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, sans-serif\" "
         "font-size=\"17\" font-weight=\"700\">"
      << xml_escape(title) << "</text>\n";

  // Panel headers
  auto panel_caption = [](const PlanResult& r) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << r.algorithm_name << " — Cost: " << r.total_cost
        << " | Expanded: " << r.metrics.nodes_expanded << " | " << r.metrics.runtime_us << " us";
    return oss.str();
  };

  const int left_x = margin;
  const int right_x = margin + panel_w + gap;

  svg << "  <text x=\"" << left_x
      << "\" y=\"58\" fill=\"#fbbf24\" font-family=\"monospace\" font-size=\"12\" "
         "font-weight=\"bold\">"
      << xml_escape(panel_caption(left)) << "</text>\n";
  svg << "  <text x=\"" << right_x
      << "\" y=\"58\" fill=\"#38bdf8\" font-family=\"monospace\" font-size=\"12\" "
         "font-weight=\"bold\">"
      << xml_escape(panel_caption(right)) << "</text>\n";

  render_map_panel(svg, map, left.path, empty_smooth, waypoints, left.explored_nodes, left_x,
                   header_h, cell_px, true, true, true);
  render_map_panel(svg, map, right.path, empty_smooth, waypoints, right.explored_nodes, right_x,
                   header_h, cell_px, true, true, true);

  // Reduction summary footer
  const double reduction =
      (left.metrics.nodes_expanded > 0)
          ? (100.0 * (1.0 - static_cast<double>(right.metrics.nodes_expanded) /
                                static_cast<double>(left.metrics.nodes_expanded)))
          : 0.0;
  std::ostringstream footer;
  footer << std::fixed << std::setprecision(1)
         << "Search Space Pruning: " << right.algorithm_name << " achieves exact optimal cost ("
         << std::setprecision(2) << right.total_cost << ") while expanding " << std::setprecision(1)
         << reduction << "% fewer nodes than " << left.algorithm_name
         << " (Blue tint = explored cells).";

  svg << "  <text x=\"" << margin << "\" y=\"" << (header_h + panel_h + 28)
      << "\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"12\">"
      << xml_escape(footer.str()) << "</text>\n";

  svg << "</svg>\n";
  return svg.str();
}

bool SvgExporter::write_comparison_to_file(const std::string& path,
                                           const GridMap& map,
                                           const PlanResult& left,
                                           const PlanResult& right,
                                           GridPos start,
                                           GridPos goal,
                                           std::string_view title,
                                           int cell_px) {
  return write_string_file(path,
                           to_comparison_svg(map, left, right, start, goal, title, cell_px));
}

}  // namespace uav_planner
