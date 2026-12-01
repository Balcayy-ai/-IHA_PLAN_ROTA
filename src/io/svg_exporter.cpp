#include "uav_planner/io/svg_exporter.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace uav_planner {

namespace {

constexpr double kPi = 3.14159265358979323846;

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

std::string rgb_hex(int r, int g, int b) {
  std::ostringstream oss;
  oss << '#' << std::hex << std::setfill('0') << std::setw(2) << std::clamp(r, 0, 255)
      << std::setw(2) << std::clamp(g, 0, 255) << std::setw(2) << std::clamp(b, 0, 255);
  return oss.str();
}

/// Military topographic dark relief colormap: valley -> foothills -> highlands -> ridge peak.
std::string elevation_fill(double normalized_elev) {
  const double t = std::clamp(normalized_elev, 0.0, 1.0);
  if (t < 0.35) {
    const double u = t / 0.35;
    return rgb_hex(static_cast<int>(std::round(11.0 + 11.0 * u)),
                   static_cast<int>(std::round(22.0 + 21.0 * u)),
                   static_cast<int>(std::round(40.0 + 16.0 * u)));
  }
  if (t < 0.70) {
    const double u = (t - 0.35) / 0.35;
    return rgb_hex(static_cast<int>(std::round(22.0 + 24.0 * u)),
                   static_cast<int>(std::round(43.0 + 24.0 * u)),
                   static_cast<int>(std::round(56.0 + 14.0 * u)));
  }
  const double u = (t - 0.70) / 0.30;
  return rgb_hex(static_cast<int>(std::round(46.0 + 38.0 * u)),
                 static_cast<int>(std::round(67.0 + 30.0 * u)),
                 static_cast<int>(std::round(70.0 + 28.0 * u)));
}

std::string threat_rgba(double normalized) {
  const double t = std::clamp(normalized, 0.0, 1.0);
  int r = 0;
  int g = 0;
  int b = 0;
  if (t < 0.45) {
    const double u = t / 0.45;
    r = static_cast<int>(std::round(245.0 * u + 234.0 * (1.0 - u)));
    g = static_cast<int>(std::round(158.0 * u + 179.0 * (1.0 - u)));
    b = static_cast<int>(std::round(11.0 * u + 8.0 * (1.0 - u)));
  } else {
    const double u = (t - 0.45) / 0.55;
    r = static_cast<int>(std::round(239.0 * u + 245.0 * (1.0 - u)));
    g = static_cast<int>(std::round(48.0 * u + 158.0 * (1.0 - u)));
    b = static_cast<int>(std::round(68.0 * u + 11.0 * (1.0 - u)));
  }
  const double alpha = 0.14 + 0.58 * std::pow(t, 0.82);
  std::ostringstream oss;
  oss << "rgba(" << r << ',' << g << ',' << b << ',' << std::fixed << std::setprecision(2) << alpha
      << ')';
  return oss.str();
}

const char* survivability_color(double pct) {
  if (pct >= 88.0) {
    return "#34d399";
  }
  if (pct >= 65.0) {
    return "#fbbf24";
  }
  return "#f87171";
}

void write_svg_defs(std::ostringstream& svg) {
  svg << "  <defs>\n"
      << "    <linearGradient id=\"bgGrad\" x1=\"0\" y1=\"0\" x2=\"0\" y2=\"1\">\n"
      << "      <stop offset=\"0%\" stop-color=\"#030816\"/>\n"
      << "      <stop offset=\"100%\" stop-color=\"#071124\"/>\n"
      << "    </linearGradient>\n"
      << "    <linearGradient id=\"hudCard\" x1=\"0\" y1=\"0\" x2=\"1\" y2=\"0\">\n"
      << "      <stop offset=\"0%\" stop-color=\"#0b1528\"/>\n"
      << "      <stop offset=\"100%\" stop-color=\"#0f1d35\"/>\n"
      << "    </linearGradient>\n"
      << "    <pattern id=\"nfzHatch\" width=\"7\" height=\"7\" patternUnits=\"userSpaceOnUse\" "
         "patternTransform=\"rotate(45)\">\n"
      << "      <rect width=\"7\" height=\"7\" fill=\"#2c101b\"/>\n"
      << "      <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"7\" stroke=\"#fb7185\" stroke-width=\"1.8\" "
         "stroke-opacity=\"0.7\"/>\n"
      << "    </pattern>\n"
      << "    <pattern id=\"shadowHatch\" width=\"6\" height=\"6\" patternUnits=\"userSpaceOnUse\" "
         "patternTransform=\"rotate(-45)\">\n"
      << "      <rect width=\"6\" height=\"6\" fill=\"#06111e\" fill-opacity=\"0.42\"/>\n"
      << "      <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"6\" stroke=\"#38bdf8\" stroke-width=\"0.9\" "
         "stroke-opacity=\"0.18\"/>\n"
      << "    </pattern>\n"
      << "    <radialGradient id=\"radarSweepGrad\" cx=\"50%\" cy=\"50%\" r=\"50%\">\n"
      << "      <stop offset=\"0%\" stop-color=\"#f87171\" stop-opacity=\"0.30\"/>\n"
      << "      <stop offset=\"100%\" stop-color=\"#f87171\" stop-opacity=\"0.02\"/>\n"
      << "    </radialGradient>\n"
      << "    <filter id=\"routeGlow\" x=\"-25%\" y=\"-25%\" width=\"150%\" height=\"150%\">\n"
      << "      <feGaussianBlur stdDeviation=\"2.4\" result=\"blur\"/>\n"
      << "      <feMerge>\n"
      << "        <feMergeNode in=\"blur\"/>\n"
      << "        <feMergeNode in=\"SourceGraphic\"/>\n"
      << "      </feMerge>\n"
      << "    </filter>\n"
      << "  </defs>\n";
}

/// Builds a smooth quadratic-Bezier filleted SVG path string from discrete waypoints,
/// approximating realistic fixed-wing UAV banking turns at each waypoint vertex.
std::string build_filleted_flight_path(const std::vector<GridPos>& pts, int cell_px) {
  if (pts.size() < 2) {
    return {};
  }
  auto to_px = [cell_px](GridPos p) -> std::pair<double, double> {
    return {(static_cast<double>(p.x) + 0.5) * static_cast<double>(cell_px),
            (static_cast<double>(p.y) + 0.5) * static_cast<double>(cell_px)};
  };

  std::ostringstream d;
  d << std::fixed << std::setprecision(1);
  const auto [sx, sy] = to_px(pts.front());
  d << "M " << sx << ' ' << sy;

  if (pts.size() == 2) {
    const auto [ex, ey] = to_px(pts.back());
    d << " L " << ex << ' ' << ey;
    return d.str();
  }

  const double max_fillet = static_cast<double>(cell_px) * 1.15;
  for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
    const auto [p0x, p0y] = to_px(pts[i - 1]);
    const auto [p1x, p1y] = to_px(pts[i]);
    const auto [p2x, p2y] = to_px(pts[i + 1]);

    const double v1x = p0x - p1x;
    const double v1y = p0y - p1y;
    const double v2x = p2x - p1x;
    const double v2y = p2y - p1y;
    const double l1 = std::hypot(v1x, v1y);
    const double l2 = std::hypot(v2x, v2y);

    if (l1 < 1e-3 || l2 < 1e-3) {
      d << " L " << p1x << ' ' << p1y;
      continue;
    }

    const double fillet = std::min({max_fillet, l1 * 0.35, l2 * 0.35});
    const double in_x = p1x + (v1x / l1) * fillet;
    const double in_y = p1y + (v1y / l1) * fillet;
    const double out_x = p1x + (v2x / l2) * fillet;
    const double out_y = p1y + (v2y / l2) * fillet;

    d << " L " << in_x << ' ' << in_y << " Q " << p1x << ' ' << p1y << ' ' << out_x << ' ' << out_y;
  }

  const auto [ex, ey] = to_px(pts.back());
  d << " L " << ex << ' ' << ey;
  return d.str();
}

/// Draws a crisp fixed-wing tactical UAV silhouette oriented along heading_deg.
void render_uav_icon(std::ostringstream& svg,
                     double cx,
                     double cy,
                     double heading_deg,
                     const std::string& color,
                     double scale = 1.0) {
  svg << "    <g transform=\"translate(" << std::fixed << std::setprecision(1) << cx << ',' << cy
      << ") rotate(" << heading_deg << ") scale(" << scale << ")\" filter=\"url(#routeGlow)\">\n"
      // Fuselage + swept wings + V-tail (pointing +X)
      << "      <path d=\"M 11,0 L 3,-2 L -1,-12 L -3,-12 L -1,-2 L -8,-1.5 L -11,-5.5 L -12.5,-5.5 "
         "L -10.5,0 L -12.5,5.5 L -11,5.5 L -8,1.5 L -1,2 L -3,12 L -1,12 L 3,2 Z\" "
         "fill=\""
      << color << "\" stroke=\"#020617\" stroke-width=\"1.1\" stroke-linejoin=\"round\"/>\n"
      << "    </g>\n";
}

/// Draws directional heading chevrons and a UAV icon along a trajectory.
void render_trajectory_accents(std::ostringstream& svg,
                               const std::vector<GridPos>& pts,
                               int cell_px,
                               const std::string& color,
                               bool draw_uav_aircraft) {
  if (pts.size() < 2) {
    return;
  }

  // Place a UAV aircraft near 45% along polyline arc length
  double total_len = 0.0;
  std::vector<double> cum_len(pts.size(), 0.0);
  for (std::size_t i = 1; i < pts.size(); ++i) {
    total_len += std::hypot(static_cast<double>(pts[i].x - pts[i - 1].x),
                            static_cast<double>(pts[i].y - pts[i - 1].y));
    cum_len[i] = total_len;
  }
  if (total_len < 2.0) {
    return;
  }

  auto sample_at = [&](double target_s) -> std::tuple<double, double, double> {
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (cum_len[i] >= target_s) {
        const double seg_len = std::max(1e-6, cum_len[i] - cum_len[i - 1]);
        const double u = (target_s - cum_len[i - 1]) / seg_len;
        const double gx =
            static_cast<double>(pts[i - 1].x) + u * static_cast<double>(pts[i].x - pts[i - 1].x);
        const double gy =
            static_cast<double>(pts[i - 1].y) + u * static_cast<double>(pts[i].y - pts[i - 1].y);
        const double angle =
            std::atan2(static_cast<double>(pts[i].y - pts[i - 1].y),
                       static_cast<double>(pts[i].x - pts[i - 1].x)) *
            (180.0 / kPi);
        return {(gx + 0.5) * static_cast<double>(cell_px),
                (gy + 0.5) * static_cast<double>(cell_px), angle};
      }
    }
    return {0.0, 0.0, 0.0};
  };

  // Directional chevrons at 22% and 76% of route
  for (const double frac : {0.22, 0.76}) {
    const auto [cx, cy, ang] = sample_at(total_len * frac);
    svg << "    <g transform=\"translate(" << std::fixed << std::setprecision(1) << cx << ',' << cy
        << ") rotate(" << ang << ")\">\n"
        << "      <polygon points=\"5,0 -3.5,-3.8 -1.5,0 -3.5,3.8\" fill=\"" << color
        << "\" stroke=\"#020617\" stroke-width=\"0.7\"/>\n"
        << "    </g>\n";
  }

  if (draw_uav_aircraft) {
    const auto [ux, uy, uang] = sample_at(total_len * 0.48);
    const double icon_scale = std::clamp(static_cast<double>(cell_px) / 16.0, 0.75, 1.15);
    render_uav_icon(svg, ux, uy, uang, color, icon_scale);
  }
}

void render_km_rulers_and_compass(std::ostringstream& svg,
                                  const GridMap& map,
                                  int origin_x,
                                  int origin_y,
                                  int cell_px,
                                  const FlightProfile& profile) {
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const double km_per_cell = profile.cell_size_m / 1000.0;

  // Choose readable tick stride (~60-90 px apart)
  const int tick_cells = std::max(4, static_cast<int>(std::round(72.0 / static_cast<double>(cell_px))));

  svg << "  <g font-family=\"monospace\" font-size=\"9.5\" fill=\"#64748b\">\n";
  for (int x = 0; x <= map.width(); x += tick_cells) {
    const int px = origin_x + x * cell_px;
    const double km = static_cast<double>(x) * km_per_cell;
    svg << "    <line x1=\"" << px << "\" y1=\"" << (origin_y - 4) << "\" x2=\"" << px << "\" y2=\""
        << origin_y << "\" stroke=\"#475569\" stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << px << "\" y=\"" << (origin_y - 7) << "\" text-anchor=\"middle\">"
        << std::fixed << std::setprecision(1) << km << "km</text>\n";
  }
  for (int y = 0; y <= map.height(); y += tick_cells) {
    const int py = origin_y + y * cell_px;
    const double km = static_cast<double>(y) * km_per_cell;
    svg << "    <line x1=\"" << (origin_x - 4) << "\" y1=\"" << py << "\" x2=\"" << origin_x
        << "\" y2=\"" << py << "\" stroke=\"#475569\" stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << (origin_x - 7) << "\" y=\"" << (py + 3)
        << "\" text-anchor=\"end\">" << std::fixed << std::setprecision(1) << km << "</text>\n";
  }
  svg << "  </g>\n";

  // Compact North Compass Rose (top-right inside map frame)
  const int comp_x = origin_x + map_w - 24;
  const int comp_y = origin_y + 24;
  svg << "  <g transform=\"translate(" << comp_x << ',' << comp_y << ")\">\n"
      << "    <circle cx=\"0\" cy=\"0\" r=\"16\" fill=\"#020617\" fill-opacity=\"0.72\" "
         "stroke=\"#334155\" stroke-width=\"1\"/>\n"
      << "    <polygon points=\"0,-11 3.5,2 0,-1 -3.5,2\" fill=\"#38bdf8\"/>\n"
      << "    <polygon points=\"0,11 3.5,-2 0,1 -3.5,-2\" fill=\"#475569\"/>\n"
      << "    <text x=\"0\" y=\"-12.5\" text-anchor=\"middle\" fill=\"#e2e8f0\" "
         "font-family=\"monospace\" font-size=\"8\" font-weight=\"bold\">N</text>\n"
      << "  </g>\n";

  // Ambient Wind Vector Pill (when wind is non-zero)
  if (!profile.wind.is_calm()) {
    const double w_deg = std::atan2(profile.wind.vy_mps, profile.wind.vx_mps) * (180.0 / kPi);
    const int wx = origin_x + map_w - 118;
    const int wy = origin_y + 10;
    svg << "  <g>\n"
        << "    <rect x=\"" << wx << "\" y=\"" << wy
        << "\" width=\"72\" height=\"26\" rx=\"4\" fill=\"#020617\" fill-opacity=\"0.78\" "
           "stroke=\"#38bdf8\" stroke-opacity=\"0.45\" stroke-width=\"0.9\"/>\n"
        << "    <text x=\"" << (wx + 6) << "\" y=\"" << (wy + 10)
        << "\" fill=\"#64748b\" font-family=\"monospace\" font-size=\"7.5\" "
           "font-weight=\"bold\">WIND</text>\n"
        << "    <text x=\"" << (wx + 6) << "\" y=\"" << (wy + 21)
        << "\" fill=\"#7dd3fc\" font-family=\"monospace\" font-size=\"9.5\" font-weight=\"bold\">"
        << std::fixed << std::setprecision(0) << profile.wind.speed_mps() << "m/s</text>\n"
        << "    <g transform=\"translate(" << (wx + 56) << ',' << (wy + 14) << ") rotate("
        << std::setprecision(1) << w_deg << ")\">\n"
        << "      <line x1=\"-7\" y1=\"0\" x2=\"6\" y2=\"0\" stroke=\"#38bdf8\" "
           "stroke-width=\"1.6\"/>\n"
        << "      <polygon points=\"8,0 2,-3.5 3.5,0 2,3.5\" fill=\"#38bdf8\"/>\n"
        << "    </g>\n"
        << "  </g>\n";
  }

  // Physical Scale Bar (bottom-right inside map frame)
  const double bar_km = (map.width() * km_per_cell >= 8.0) ? 2.0 : 1.0;
  const int bar_px = static_cast<int>(std::round((bar_km / km_per_cell) * static_cast<double>(cell_px)));
  if (bar_px >= 24 && bar_px <= map_w / 3) {
    const int bx = origin_x + map_w - bar_px - 14;
    const int by = origin_y + map_h - 14;
    svg << "  <g>\n"
        << "    <rect x=\"" << (bx - 6) << "\" y=\"" << (by - 15) << "\" width=\"" << (bar_px + 12)
        << "\" height=\"22\" rx=\"3\" fill=\"#020617\" fill-opacity=\"0.72\" stroke=\"#334155\" "
           "stroke-width=\"0.8\"/>\n"
        << "    <line x1=\"" << bx << "\" y1=\"" << by << "\" x2=\"" << (bx + bar_px) << "\" y2=\""
        << by << "\" stroke=\"#e2e8f0\" stroke-width=\"2\"/>\n"
        << "    <line x1=\"" << bx << "\" y1=\"" << (by - 4) << "\" x2=\"" << bx << "\" y2=\""
        << (by + 2) << "\" stroke=\"#e2e8f0\" stroke-width=\"1.5\"/>\n"
        << "    <line x1=\"" << (bx + bar_px) << "\" y1=\"" << (by - 4) << "\" x2=\""
        << (bx + bar_px) << "\" y2=\"" << (by + 2) << "\" stroke=\"#e2e8f0\" stroke-width=\"1.5\"/>\n"
        << "    <text x=\"" << (bx + bar_px / 2) << "\" y=\"" << (by - 5)
        << "\" text-anchor=\"middle\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"9\">"
        << std::fixed << std::setprecision(1) << bar_km << " km</text>\n"
        << "  </g>\n";
  }
}

void render_base_terrain_and_threats(std::ostringstream& svg,
                                     const GridMap& map,
                                     const std::vector<GridPos>& explored,
                                     int cell_px,
                                     bool show_explored,
                                     bool show_grid_lines,
                                     bool show_threat_rings,
                                     bool show_contours,
                                     const FlightProfile& profile) {
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const double max_threat = std::max(map.max_threat(), 1e-9);
  const double max_elev = map.max_elevation();
  const bool has_terrain = max_elev > 1.0;

  // Clip map interior cleanly so radar circles/sweeps never spill outside map frame
  const std::string clip_id = "mapClip_" + std::to_string(map_w) + "_" + std::to_string(map_h);
  svg << "    <clipPath id=\"" << clip_id << "\"><rect x=\"0\" y=\"0\" width=\"" << map_w
      << "\" height=\"" << map_h << "\" rx=\"4\"/></clipPath>\n";
  svg << "    <rect x=\"0\" y=\"0\" width=\"" << map_w << "\" height=\"" << map_h
      << "\" fill=\"#081120\" rx=\"4\"/>\n";

  svg << "    <g clip-path=\"url(#" << clip_id << ")\">\n";

  // 1. Topographic elevation relief layer
  if (has_terrain) {
    for (int y = 0; y < map.height(); ++y) {
      for (int x = 0; x < map.width(); ++x) {
        const double elev = map.elevation_at({x, y});
        if (elev > 15.0) {
          svg << "      <rect x=\"" << (x * cell_px) << "\" y=\"" << (y * cell_px) << "\" width=\""
              << cell_px << "\" height=\"" << cell_px << "\" fill=\""
              << elevation_fill(elev / max_elev) << "\"/>\n";
        }
      }
    }

    // Subtle elevation contour bands (every 350 m)
    if (show_contours && cell_px >= 10) {
      constexpr double kContourStep = 350.0;
      svg << "      <g stroke=\"#94a3b8\" stroke-opacity=\"0.20\" stroke-width=\"0.9\">\n";
      for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
          const int band = static_cast<int>(map.elevation_at({x, y}) / kContourStep);
          if (x + 1 < map.width()) {
            const int band_r = static_cast<int>(map.elevation_at({x + 1, y}) / kContourStep);
            if (band != band_r) {
              const int lx = (x + 1) * cell_px;
              svg << "        <line x1=\"" << lx << "\" y1=\"" << (y * cell_px) << "\" x2=\"" << lx
                  << "\" y2=\"" << ((y + 1) * cell_px) << "\"/>\n";
            }
          }
          if (y + 1 < map.height()) {
            const int band_d = static_cast<int>(map.elevation_at({x, y + 1}) / kContourStep);
            if (band != band_d) {
              const int ly = (y + 1) * cell_px;
              svg << "        <line x1=\"" << (x * cell_px) << "\" y1=\"" << ly << "\" x2=\""
                  << ((x + 1) * cell_px) << "\" y2=\"" << ly << "\"/>\n";
            }
          }
        }
      }
      svg << "      </g>\n";
    }
  }

  // 2. Explored search frontier overlay
  if (show_explored && !explored.empty()) {
    svg << "      <g fill=\"#38bdf8\" fill-opacity=\"0.20\">\n";
    for (const GridPos& p : explored) {
      svg << "        <rect x=\"" << (p.x * cell_px) << "\" y=\"" << (p.y * cell_px)
          << "\" width=\"" << cell_px << "\" height=\"" << cell_px << "\"/>\n";
    }
    svg << "      </g>\n";
  }

  // 3. Threat heatmap, terrain-masked radar shadow zones, safety buffers, and NFZs
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      const GridPos pos{x, y};
      const Cell& cell = map.at(pos);
      const int px = x * cell_px;
      const int py = y * cell_px;

      if (cell.type == CellType::NoFlyZone) {
        svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px
            << "\" fill=\"url(#nfzHatch)\" stroke=\"#fb7185\" stroke-width=\"0.55\" "
               "stroke-opacity=\"0.55\"/>\n";
      } else if (cell.type == CellType::SafetyBuffer) {
        svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px
            << "\" fill=\"#f59e0b\" fill-opacity=\"0.16\" stroke=\"#f59e0b\" "
               "stroke-opacity=\"0.28\" stroke-width=\"0.45\"/>\n";
      } else if (cell.threat_intensity > 1e-6) {
        svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px << "\" fill=\""
            << threat_rgba(cell.threat_intensity / max_threat) << "\"/>\n";
      } else {
        // Highlight genuine radar-shadowed dead zones (inside a masked radar's range but occluded)
        bool in_radar_shadow = false;
        for (const ThreatSource& t : map.threats()) {
          if (t.terrain_masked && t.evaluate_at(pos) > 0.05) {
            in_radar_shadow = true;
            break;
          }
        }
        if (in_radar_shadow) {
          svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
              << "\" height=\"" << cell_px << "\" fill=\"url(#shadowHatch)\"/>\n";
        }
      }
    }
  }

  // 4. Subtle tactical grid lines
  if (show_grid_lines && cell_px >= 9) {
    svg << "      <g stroke=\"#1e293b\" stroke-opacity=\"0.55\" stroke-width=\"0.55\">\n";
    for (int x = 1; x < map.width(); ++x) {
      svg << "        <line x1=\"" << (x * cell_px) << "\" y1=\"0\" x2=\"" << (x * cell_px)
          << "\" y2=\"" << map_h << "\"/>\n";
    }
    for (int y = 1; y < map.height(); ++y) {
      svg << "        <line x1=\"0\" y1=\"" << (y * cell_px) << "\" x2=\"" << map_w << "\" y2=\""
          << (y * cell_px) << "\"/>\n";
    }
    svg << "      </g>\n";
  }

  // 5. Concentric radar range rings, sweep sector accents, and tactical APP-6-style emitter pills
  if (show_threat_rings) {
    const double km_per_cell = profile.cell_size_m / 1000.0;
    for (std::size_t idx = 0; idx < map.threats().size(); ++idx) {
      const ThreatSource& t = map.threats()[idx];
      const double cx = (static_cast<double>(t.center.x) + 0.5) * static_cast<double>(cell_px);
      const double cy = (static_cast<double>(t.center.y) + 0.5) * static_cast<double>(cell_px);
      const double r_px = t.radius * static_cast<double>(cell_px);

      // Subtle sweep wedge sector
      const double ang1 = (-0.55 + 0.85 * static_cast<double>(idx % 5));
      const double ang2 = ang1 + 0.52;
      const double x1 = cx + r_px * std::cos(ang1);
      const double y1 = cy + r_px * std::sin(ang1);
      const double x2 = cx + r_px * std::cos(ang2);
      const double y2 = cy + r_px * std::sin(ang2);
      svg << "      <path d=\"M " << std::fixed << std::setprecision(1) << cx << ',' << cy << " L "
          << x1 << ',' << y1 << " A " << r_px << ',' << r_px << " 0 0,1 " << x2 << ',' << y2
          << " Z\" fill=\"url(#radarSweepGrad)\"/>\n";

      // Inner 55% lethal zone ring & outer 100% detection perimeter ring
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << (r_px * 0.55)
          << "\" fill=\"none\" stroke=\"#fb7185\" stroke-width=\"0.8\" stroke-dasharray=\"3 3\" "
             "stroke-opacity=\"0.55\"/>\n";
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << r_px
          << "\" fill=\"none\" stroke=\"#f87171\" stroke-width=\"1.25\" stroke-dasharray=\"6 4\" "
             "stroke-opacity=\"0.82\"/>\n";

      // Hostile radar diamond symbol
      svg << "      <polygon points=\"" << cx << ',' << (cy - 5.5) << ' ' << (cx + 5.5) << ',' << cy
          << ' ' << cx << ',' << (cy + 5.5) << ' ' << (cx - 5.5) << ',' << cy
          << "\" fill=\"#dc2626\" stroke=\"#fee2e2\" stroke-width=\"1.1\"/>\n";
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"1.6\" fill=\"#fef2f2\"/>\n";

      // Label pill
      std::ostringstream tag;
      tag << t.id << " · " << std::fixed << std::setprecision(1) << (t.radius * km_per_cell)
          << "km";
      if (t.terrain_masked) {
        tag << " [LOS]";
      }
      const std::string tag_str = tag.str();
      const int pill_w = static_cast<int>(tag_str.size()) * 6 + 10;
      const double tx = std::clamp(cx + 8.0, 4.0, static_cast<double>(map_w - pill_w - 4));
      const double ty = std::clamp(cy - 18.0, 4.0, static_cast<double>(map_h - 18));

      svg << "      <rect x=\"" << tx << "\" y=\"" << ty << "\" width=\"" << pill_w
          << "\" height=\"14\" rx=\"3\" fill=\"#090f1d\" fill-opacity=\"0.86\" stroke=\"#ef4444\" "
             "stroke-opacity=\"0.55\" stroke-width=\"0.8\"/>\n";
      svg << "      <text x=\"" << (tx + 5.0) << "\" y=\"" << (ty + 10.2)
          << "\" fill=\"#fecaca\" font-family=\"monospace\" font-size=\"9.2\" font-weight=\"bold\">"
          << xml_escape(tag_str) << "</text>\n";
    }
  }

  svg << "    </g>\n";
  // Crisp outer tactical border
  svg << "    <rect x=\"0\" y=\"0\" width=\"" << map_w << "\" height=\"" << map_h
      << "\" fill=\"none\" stroke=\"#334155\" stroke-width=\"1.5\" rx=\"4\"/>\n";
}

void render_waypoint_markers(std::ostringstream& svg,
                             const std::vector<GridPos>& waypoints,
                             int cell_px) {
  const double marker_r = std::max(6.0, static_cast<double>(cell_px) * 0.44);
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const double cx = (static_cast<double>(waypoints[i].x) + 0.5) * static_cast<double>(cell_px);
    const double cy = (static_cast<double>(waypoints[i].y) + 0.5) * static_cast<double>(cell_px);
    const char* fill = "#facc15";
    const char* ring = "#fef08a";
    std::string label = "W" + std::to_string(i);
    if (i == 0) {
      fill = "#22c55e";
      ring = "#86efac";
      label = "S";
    } else if (i + 1 == waypoints.size()) {
      fill = "#e879f9";
      ring = "#f5d0fe";
      label = "G";
    }
    svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << cx << "\" cy=\"" << cy
        << "\" r=\"" << (marker_r + 3.0) << "\" fill=\"none\" stroke=\"" << ring
        << "\" stroke-width=\"1\" stroke-opacity=\"0.55\"/>\n";
    svg << "    <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << marker_r << "\" fill=\""
        << fill << "\" stroke=\"#020617\" stroke-width=\"1.6\"/>\n";
    svg << "    <text x=\"" << cx << "\" y=\"" << (cy + 3.4)
        << "\" text-anchor=\"middle\" fill=\"#020617\" font-family=\"monospace\" "
           "font-size=\"9.5\" font-weight=\"bold\">"
        << label << "</text>\n";
  }
}

void render_kpi_pill(std::ostringstream& svg,
                     int x,
                     int y,
                     int width,
                     std::string_view label,
                     std::string_view value,
                     const char* accent_color) {
  svg << "  <g>\n"
      << "    <rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << width
      << "\" height=\"34\" rx=\"5\" fill=\"#0b1528\" stroke=\"#1e293b\" stroke-width=\"1\"/>\n"
      << "    <rect x=\"" << x << "\" y=\"" << y << "\" width=\"3\" height=\"34\" rx=\"1.5\" fill=\""
      << accent_color << "\"/>\n"
      << "    <text x=\"" << (x + 10) << "\" y=\"" << (y + 12)
      << "\" fill=\"#64748b\" font-family=\"monospace\" font-size=\"8.5\" font-weight=\"bold\">"
      << xml_escape(label) << "</text>\n"
      << "    <text x=\"" << (x + 10) << "\" y=\"" << (y + 27) << "\" fill=\"" << accent_color
      << "\" font-family=\"monospace\" font-size=\"12.5\" font-weight=\"bold\">"
      << xml_escape(value) << "</text>\n"
      << "  </g>\n";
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
  const int cell_px = std::max(8, options.cell_px);
  const int left_pad = 44;
  const int right_pad = 22;
  const int header_h = 98;
  const int footer_h = 46;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(760, left_pad + map_w + right_pad);
  const int total_h = header_h + map_h + footer_h + 14;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = header_h;

  std::vector<GridPos> all_explored;
  if (options.show_explored) {
    for (const auto& leg : mission.legs) {
      all_explored.insert(all_explored.end(), leg.explored_nodes.begin(), leg.explored_nodes.end());
    }
  }

  const FlightTelemetry tele = FlightTelemetry::compute(
      map, mission.stitched_path, mission.geometric_distance, mission.smoothed_distance,
      mission.cumulative_risk, options.flight_profile);

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"url(#bgGrad)\"/>\n";

  // Top GCS header bar
  svg << "  <rect x=\"14\" y=\"10\" width=\"" << (total_w - 28)
      << "\" height=\"64\" rx=\"7\" fill=\"url(#hudCard)\" stroke=\"#1e293b\" stroke-width=\"1.2\"/>\n";
  svg << "  <text x=\"26\" y=\"30\" fill=\"#38bdf8\" font-family=\"monospace\" font-size=\"9.5\" "
         "font-weight=\"bold\" letter-spacing=\"1.2\">TACTICAL GCS · MISSION PLANNER</text>\n";
  svg << "  <text x=\"26\" y=\"50\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, "
         "sans-serif\" font-size=\"16\" font-weight=\"700\">"
      << xml_escape(options.title) << "</text>\n";
  svg << "  <text x=\"26\" y=\"65\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"10.5\">"
      << xml_escape(mission.algorithm_name) << " · Grid " << map.width() << 'x' << map.height()
      << " (" << std::fixed << std::setprecision(1)
      << (static_cast<double>(map.width()) * options.flight_profile.cell_size_m / 1000.0) << "x"
      << (static_cast<double>(map.height()) * options.flight_profile.cell_size_m / 1000.0)
      << " km)</text>\n";

  // Right-side KPI telemetry pills
  if (mission.found()) {
    std::ostringstream dist_val, surv_val, nodes_val, cpu_val;
    dist_val << std::fixed << std::setprecision(2) << tele.smoothed_distance_km << " km";
    surv_val << std::fixed << std::setprecision(1) << tele.survival_probability_pct << '%';
    nodes_val << mission.total_metrics.nodes_expanded;
    cpu_val << std::fixed << std::setprecision(2)
            << (static_cast<double>(mission.total_metrics.runtime_us) / 1000.0) << " ms";

    const int pill_y = 25;
    const int rx = total_w - 24;
    render_kpi_pill(svg, rx - 82, pill_y, 82, "CPU", cpu_val.str(), "#a78bfa");
    render_kpi_pill(svg, rx - 172, pill_y, 84, "EXPANDED", nodes_val.str(), "#38bdf8");
    render_kpi_pill(svg, rx - 274, pill_y, 96, "SURVIVABILITY", surv_val.str(),
                    survivability_color(tele.survival_probability_pct));
    render_kpi_pill(svg, rx - 356, pill_y, 76, "ETE", tele.format_ete(), "#fbbf24");
    render_kpi_pill(svg, rx - 452, pill_y, 90, "DISTANCE", dist_val.str(), "#e2e8f0");
  }

  // Main map panel
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, all_explored, cell_px, options.show_explored,
                                  options.show_grid_lines, options.show_threat_rings,
                                  options.show_contours, options.flight_profile);

  // Discrete A* grid route
  if (mission.stitched_path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"#38bdf8\" stroke-opacity=\""
        << (mission.smoothed_path.size() >= 2 ? "0.45" : "0.95") << "\" stroke-width=\""
        << std::max(1.8, static_cast<double>(cell_px) *
                             (mission.smoothed_path.size() >= 2 ? 0.14 : 0.22))
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"";
    if (mission.smoothed_path.size() < 2) {
      svg << " filter=\"url(#routeGlow)\"";
    } else {
      svg << " stroke-dasharray=\"3 3\"";
    }
    svg << " points=\"";
    for (std::size_t i = 0; i < mission.stitched_path.size(); ++i) {
      const double px =
          (static_cast<double>(mission.stitched_path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py =
          (static_cast<double>(mission.stitched_path[i].y) + 0.5) * static_cast<double>(cell_px);
      if (i > 0) {
        svg << ' ';
      }
      svg << std::fixed << std::setprecision(1) << px << ',' << py;
    }
    svg << "\"/>\n";
  }

  // Curved fixed-wing smoothed flight trajectory + UAV aircraft icon
  if (mission.smoothed_path.size() >= 2) {
    const std::string d_path = build_filleted_flight_path(mission.smoothed_path, cell_px);
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"#38bdf8\" stroke-width=\""
        << std::max(2.6, static_cast<double>(cell_px) * 0.22)
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\" filter=\"url(#routeGlow)\"/>\n";
    svg << "    <path d=\"" << d_path
        << "\" fill=\"none\" stroke=\"#e0f2fe\" stroke-width=\"1.0\" stroke-opacity=\"0.85\"/>\n";

    // Subtle smoothed turn nodes
    for (std::size_t i = 1; i + 1 < mission.smoothed_path.size(); ++i) {
      const double px =
          (static_cast<double>(mission.smoothed_path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py =
          (static_cast<double>(mission.smoothed_path[i].y) + 0.5) * static_cast<double>(cell_px);
      svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << px << "\" cy=\"" << py
          << "\" r=\"2.4\" fill=\"#fbbf24\" stroke=\"#020617\" stroke-width=\"0.9\"/>\n";
    }
    render_trajectory_accents(svg, mission.smoothed_path, cell_px, "#38bdf8", true);
  } else if (mission.stitched_path.size() >= 2) {
    render_trajectory_accents(svg, mission.stitched_path, cell_px, "#38bdf8", true);
  }

  render_waypoint_markers(svg, mission.requested_waypoints, cell_px);
  svg << "  </g>\n";

  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px,
                               options.flight_profile);

  // Footer tactical legend bar
  const int ly = map_origin_y + map_h + 28;
  svg << "  <g font-family=\"monospace\" font-size=\"10.5\" fill=\"#cbd5e1\">\n"
      << "    <rect x=\"24\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"url(#nfzHatch)\" stroke=\"#fb7185\"/>\n"
      << "    <text x=\"41\" y=\"" << ly << "\">NFZ / Peak</text>\n"
      << "    <rect x=\"122\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"#ef4444\" fill-opacity=\"0.68\"/>\n"
      << "    <text x=\"139\" y=\"" << ly << "\">Radar Field</text>\n"
      << "    <rect x=\"226\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"url(#shadowHatch)\" stroke=\"#38bdf8\" "
         "stroke-opacity=\"0.4\"/>\n"
      << "    <text x=\"243\" y=\"" << ly << "\">Radar Shadow (LOS)</text>\n"
      << "    <line x1=\"378\" y1=\"" << (ly - 4) << "\" x2=\"402\" y2=\"" << (ly - 4)
      << "\" stroke=\"#38bdf8\" stroke-width=\"3\"/>\n"
      << "    <text x=\"408\" y=\"" << ly << "\">UAV Trajectory</text>\n"
      << "    <rect x=\"518\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"#2e4245\" stroke=\"#94a3b8\" stroke-opacity=\"0.4\"/>\n"
      << "    <text x=\"535\" y=\"" << ly << "\">Terrain Relief</text>\n"
      << "  </g>\n";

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
                                           int cell_px,
                                           const FlightProfile& profile) {
  cell_px = std::max(8, cell_px);
  const int left_pad = 42;
  const int right_pad = 22;
  const int gap = 46;
  const int header_h = 110;
  const int footer_h = 52;
  const int panel_w = map.width() * cell_px;
  const int panel_h = map.height() * cell_px;
  const int total_w = left_pad + 2 * panel_w + gap + right_pad;
  const int total_h = header_h + panel_h + footer_h + 12;

  const std::vector<GridPos> waypoints{start, goal};
  const double reduction =
      (left.metrics.nodes_expanded > 0)
          ? (100.0 * (1.0 - static_cast<double>(right.metrics.nodes_expanded) /
                                static_cast<double>(left.metrics.nodes_expanded)))
          : 0.0;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"url(#bgGrad)\"/>\n";

  // Header card
  svg << "  <rect x=\"14\" y=\"10\" width=\"" << (total_w - 28)
      << "\" height=\"54\" rx=\"7\" fill=\"url(#hudCard)\" stroke=\"#1e293b\" stroke-width=\"1.2\"/>\n";
  svg << "  <text x=\"26\" y=\"31\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, "
         "sans-serif\" font-size=\"16\" font-weight=\"700\">"
      << xml_escape(title) << "</text>\n";

  std::ostringstream sub;
  sub << std::fixed << std::setprecision(1) << "Exact Optimal Cost Match (C* = "
      << std::setprecision(2) << right.total_cost << ") · " << right.algorithm_name
      << " prunes " << std::setprecision(1) << reduction << "% of search space ("
      << right.metrics.nodes_expanded << " vs " << left.metrics.nodes_expanded
      << " expanded nodes)";
  svg << "  <text x=\"26\" y=\"51\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"11.5\">"
      << xml_escape(sub.str()) << "</text>\n";

  const int left_x = left_pad;
  const int right_x = left_pad + panel_w + gap;

  auto draw_panel = [&](const PlanResult& res, int ox, const char* accent) {
    std::ostringstream cap;
    cap << std::fixed << std::setprecision(2) << res.algorithm_name << "  |  Cost: "
        << res.total_cost << "  |  Expanded: " << res.metrics.nodes_expanded << "  |  "
        << (static_cast<double>(res.metrics.runtime_us) / 1000.0) << " ms";
    svg << "  <text x=\"" << ox << "\" y=\"83\" fill=\"" << accent
        << "\" font-family=\"monospace\" font-size=\"11.5\" font-weight=\"bold\">"
        << xml_escape(cap.str()) << "</text>\n";

    svg << "  <g transform=\"translate(" << ox << ',' << header_h << ")\">\n";
    render_base_terrain_and_threats(svg, map, res.explored_nodes, cell_px, true, true, true, true,
                                    profile);
    if (res.path.size() >= 2) {
      svg << "    <polyline fill=\"none\" stroke=\"" << accent << "\" stroke-width=\""
          << std::max(2.2, static_cast<double>(cell_px) * 0.22)
          << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\" filter=\"url(#routeGlow)\" "
             "points=\"";
      for (std::size_t i = 0; i < res.path.size(); ++i) {
        const double px = (static_cast<double>(res.path[i].x) + 0.5) * static_cast<double>(cell_px);
        const double py = (static_cast<double>(res.path[i].y) + 0.5) * static_cast<double>(cell_px);
        if (i > 0) {
          svg << ' ';
        }
        svg << std::fixed << std::setprecision(1) << px << ',' << py;
      }
      svg << "\"/>\n";
      render_trajectory_accents(svg, res.path, cell_px, accent, true);
    }
    render_waypoint_markers(svg, waypoints, cell_px);
    svg << "  </g>\n";
    render_km_rulers_and_compass(svg, map, ox, header_h, cell_px, profile);
  };

  draw_panel(left, left_x, "#fbbf24");
  draw_panel(right, right_x, "#38bdf8");

  const int fy = header_h + panel_h + 30;
  svg << "  <text x=\"" << left_pad << "\" y=\"" << fy
      << "\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"11\">"
      << "Blue translucent cells = explored search frontier · Topographic relief + [LOS] radar "
         "shadows active · Identical optimal route guaranteed by Octile admissibility.</text>\n";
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
                                           int cell_px,
                                           const FlightProfile& profile) {
  return write_string_file(
      path, to_comparison_svg(map, left, right, start, goal, title, cell_px, profile));
}

std::string SvgExporter::to_pareto_svg(const GridMap& map,
                                       const std::vector<ParetoOverlayItem>& profiles,
                                       GridPos start,
                                       GridPos goal,
                                       std::string_view title,
                                       int cell_px,
                                       const FlightProfile& flight_profile) {
  cell_px = std::max(10, cell_px);
  const int left_pad = 44;
  const int right_pad = 22;
  const int header_h = 84;
  const int card_h = 34 + static_cast<int>(profiles.size()) * 26 + 14;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(820, left_pad + map_w + right_pad);
  const int total_h = header_h + map_h + card_h + 26;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = header_h;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"url(#bgGrad)\"/>\n";

  // Header
  svg << "  <rect x=\"14\" y=\"10\" width=\"" << (total_w - 28)
      << "\" height=\"54\" rx=\"7\" fill=\"url(#hudCard)\" stroke=\"#1e293b\" stroke-width=\"1.2\"/>\n";
  svg << "  <text x=\"26\" y=\"30\" fill=\"#34d399\" font-family=\"monospace\" font-size=\"9.5\" "
         "font-weight=\"bold\" letter-spacing=\"1.2\">MULTI-PROFILE RISK / SURVIVABILITY OVERLAY</text>\n";
  svg << "  <text x=\"26\" y=\"50\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, "
         "sans-serif\" font-size=\"16\" font-weight=\"700\">"
      << xml_escape(title) << "</text>\n";

  // Map
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, {}, cell_px, false, true, true, true, flight_profile);

  // Draw each profile trajectory
  for (std::size_t idx = 0; idx < profiles.size(); ++idx) {
    const auto& item = profiles[idx];
    const auto& pts = item.smoothed_path.size() >= 2 ? item.smoothed_path : item.result.path;
    if (pts.size() < 2) {
      continue;
    }
    const std::string d_path = build_filleted_flight_path(pts, cell_px);
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"" << item.color
        << "\" stroke-width=\"" << (idx + 1 == profiles.size() ? "3.2" : "2.5")
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"";
    if (item.dashed) {
      svg << " stroke-dasharray=\"7 4\"";
    }
    if (idx + 1 == profiles.size()) {
      svg << " filter=\"url(#routeGlow)\"";
    }
    svg << "/>\n";
    render_trajectory_accents(svg, pts, cell_px, item.color, idx + 1 == profiles.size());
  }

  render_waypoint_markers(svg, {start, goal}, cell_px);
  svg << "  </g>\n";

  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px, flight_profile);

  // Bottom Pareto telemetry comparison card
  const int card_y = map_origin_y + map_h + 16;
  svg << "  <rect x=\"18\" y=\"" << card_y << "\" width=\"" << (total_w - 36) << "\" height=\""
      << card_h << "\" rx=\"7\" fill=\"url(#hudCard)\" stroke=\"#1e293b\" stroke-width=\"1.2\"/>\n";
  svg << "  <g font-family=\"monospace\" font-size=\"10.5\" fill=\"#94a3b8\" font-weight=\"bold\">\n"
      << "    <text x=\"34\" y=\"" << (card_y + 22) << "\">MISSION PROFILE</text>\n"
      << "    <text x=\"255\" y=\"" << (card_y + 22) << "\">LAMBDA</text>\n"
      << "    <text x=\"340\" y=\"" << (card_y + 22) << "\">DISTANCE</text>\n"
      << "    <text x=\"440\" y=\"" << (card_y + 22) << "\">ETE</text>\n"
      << "    <text x=\"515\" y=\"" << (card_y + 22) << "\">CUM. RISK</text>\n"
      << "    <text x=\"620\" y=\"" << (card_y + 22) << "\">EXPOSED</text>\n"
      << "    <text x=\"710\" y=\"" << (card_y + 22) << "\">P(SURVIVE)</text>\n"
      << "  </g>\n";
  svg << "  <line x1=\"28\" y1=\"" << (card_y + 29) << "\" x2=\"" << (total_w - 28) << "\" y2=\""
      << (card_y + 29) << "\" stroke=\"#1e293b\" stroke-width=\"1\"/>\n";

  for (std::size_t i = 0; i < profiles.size(); ++i) {
    const auto& item = profiles[i];
    const int ry = card_y + 49 + static_cast<int>(i) * 26;
    const double smooth_len =
        item.smoothed_path.size() >= 2
            ? [&]() {
                double total = 0.0;
                for (std::size_t k = 1; k < item.smoothed_path.size(); ++k) {
                  total += std::hypot(
                      static_cast<double>(item.smoothed_path[k].x - item.smoothed_path[k - 1].x),
                      static_cast<double>(item.smoothed_path[k].y - item.smoothed_path[k - 1].y));
                }
                return total;
              }()
            : item.result.geometric_distance;

    const FlightTelemetry tele = FlightTelemetry::compute(
        map, item.result.path, item.result.geometric_distance, smooth_len,
        item.result.cumulative_risk, flight_profile);

    svg << "  <line x1=\"34\" y1=\"" << (ry - 4) << "\" x2=\"56\" y2=\"" << (ry - 4)
        << "\" stroke=\"" << item.color << "\" stroke-width=\"3\"";
    if (item.dashed) {
      svg << " stroke-dasharray=\"5 3\"";
    }
    svg << "/>\n";

    svg << "  <g font-family=\"monospace\" font-size=\"11\" fill=\"#e2e8f0\">\n"
        << "    <text x=\"64\" y=\"" << ry << "\" fill=\"" << item.color
        << "\" font-weight=\"bold\">" << xml_escape(item.label) << "</text>\n"
        << "    <text x=\"255\" y=\"" << ry << "\">" << std::fixed << std::setprecision(1)
        << item.risk_weight << "</text>\n"
        << "    <text x=\"340\" y=\"" << ry << "\">" << std::setprecision(2)
        << tele.smoothed_distance_km << " km</text>\n"
        << "    <text x=\"440\" y=\"" << ry << "\">" << tele.format_ete() << "</text>\n"
        << "    <text x=\"515\" y=\"" << ry << "\">" << std::setprecision(2)
        << item.result.cumulative_risk << "</text>\n"
        << "    <text x=\"620\" y=\"" << ry << "\">" << std::setprecision(1)
        << tele.exposed_path_pct << "%</text>\n"
        << "    <text x=\"710\" y=\"" << ry << "\" fill=\""
        << survivability_color(tele.survival_probability_pct) << "\" font-weight=\"bold\">"
        << std::setprecision(1) << tele.survival_probability_pct << "%</text>\n"
        << "  </g>\n";
  }

  svg << "</svg>\n";
  return svg.str();
}

bool SvgExporter::write_pareto_to_file(const std::string& path,
                                       const GridMap& map,
                                       const std::vector<ParetoOverlayItem>& profiles,
                                       GridPos start,
                                       GridPos goal,
                                       std::string_view title,
                                       int cell_px,
                                       const FlightProfile& flight_profile) {
  return write_string_file(
      path, to_pareto_svg(map, profiles, start, goal, title, cell_px, flight_profile));
}

std::string SvgExporter::to_simulation_svg(const SimulationResult& sim,
                                           std::string_view title,
                                           int cell_px,
                                           const FlightProfile& flight_profile) {
  cell_px = std::max(10, cell_px);
  const GridMap& map = sim.final_map;
  const int left_pad = 44;
  const int right_pad = 22;
  const int header_h = 98;
  const int footer_h = 54;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(840, left_pad + map_w + right_pad);
  const int total_h = header_h + map_h + footer_h + 14;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = header_h;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"url(#bgGrad)\"/>\n";

  // Top GCS header bar
  svg << "  <rect x=\"14\" y=\"10\" width=\"" << (total_w - 28)
      << "\" height=\"64\" rx=\"7\" fill=\"url(#hudCard)\" stroke=\"#1e293b\" stroke-width=\"1.2\"/>\n";
  svg << "  <text x=\"26\" y=\"30\" fill=\"#fbbf24\" font-family=\"monospace\" font-size=\"9.5\" "
         "font-weight=\"bold\" letter-spacing=\"1.2\">CLOSED-LOOP DYNAMIC POP-UP REPLANNING "
         "SIMULATION</text>\n";
  svg << "  <text x=\"26\" y=\"50\" fill=\"#f8fafc\" font-family=\"system-ui, -apple-system, "
         "sans-serif\" font-size=\"16\" font-weight=\"700\">"
      << xml_escape(title) << "</text>\n";

  std::ostringstream sub;
  sub << std::fixed << std::setprecision(1) << sim.algorithm_name
      << " · Replans: " << sim.replan_events.size()
      << " · Blind P(survive): " << sim.baseline_survive_without_replan_pct
      << "% → Replanned: " << sim.telemetry.survival_probability_pct << '%';
  svg << "  <text x=\"26\" y=\"65\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"10.5\">"
      << xml_escape(sub.str()) << "</text>\n";

  // Right KPI pills
  if (sim.succeeded()) {
    std::ostringstream dist_val, fuel_val, surv_val, cpu_val;
    dist_val << std::fixed << std::setprecision(2) << sim.telemetry.smoothed_distance_km << " km";
    fuel_val << std::fixed << std::setprecision(0) << sim.telemetry.fuel_remaining_pct << '%';
    surv_val << std::fixed << std::setprecision(1) << sim.telemetry.survival_probability_pct << '%';
    const double replan_ms =
        sim.replan_events.empty()
            ? (static_cast<double>(sim.total_compute_us) / 1000.0)
            : (static_cast<double>(sim.replan_events.front().replan_runtime_us) / 1000.0);
    cpu_val << std::fixed << std::setprecision(2) << replan_ms << " ms";

    const int pill_y = 25;
    const int rx = total_w - 24;
    render_kpi_pill(svg, rx - 88, pill_y, 88, "REPLAN", cpu_val.str(), "#a78bfa");
    render_kpi_pill(svg, rx - 168, pill_y, 74, "FUEL REM", fuel_val.str(), "#38bdf8");
    render_kpi_pill(svg, rx - 270, pill_y, 96, "SURVIVABILITY", surv_val.str(),
                    survivability_color(sim.telemetry.survival_probability_pct));
    render_kpi_pill(svg, rx - 352, pill_y, 76, "ETE", sim.telemetry.format_ete(), "#fbbf24");
    render_kpi_pill(svg, rx - 448, pill_y, 90, "DISTANCE", dist_val.str(), "#e2e8f0");
  }

  // Map canvas
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, {}, cell_px, false, true, true, true, flight_profile);

  // 1. Pre-flight initial plan (dashed purple/coral showing where UAV WOULD have flown!)
  if (sim.initial_path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"#c084fc\" stroke-opacity=\"0.72\" "
           "stroke-width=\"2.2\" stroke-dasharray=\"6 4\" stroke-linecap=\"round\" points=\"";
    for (std::size_t i = 0; i < sim.initial_path.size(); ++i) {
      const double px =
          (static_cast<double>(sim.initial_path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py =
          (static_cast<double>(sim.initial_path[i].y) + 0.5) * static_cast<double>(cell_px);
      if (i > 0) {
        svg << ' ';
      }
      svg << std::fixed << std::setprecision(1) << px << ',' << py;
    }
    svg << "\"/>\n";
  }

  // 2. Executed adaptive evasive flight path (glowing emerald-cyan)
  const auto& exec_pts =
      sim.smoothed_flown_path.size() >= 2 ? sim.smoothed_flown_path : sim.flown_path;
  if (exec_pts.size() >= 2) {
    const std::string d_path = build_filleted_flight_path(exec_pts, cell_px);
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"#34d399\" stroke-width=\""
        << std::max(2.8, static_cast<double>(cell_px) * 0.22)
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\" filter=\"url(#routeGlow)\"/>\n";
    svg << "    <path d=\"" << d_path
        << "\" fill=\"none\" stroke=\"#ecfdf5\" stroke-width=\"1.0\" stroke-opacity=\"0.85\"/>\n";
    render_trajectory_accents(svg, exec_pts, cell_px, "#34d399", true);
  }

  // 3. Pop-up threat detection / replan alert markers
  for (const auto& evt : sim.replan_events) {
    const double rx = (static_cast<double>(evt.uav_position.x) + 0.5) * static_cast<double>(cell_px);
    const double ry = (static_cast<double>(evt.uav_position.y) + 0.5) * static_cast<double>(cell_px);
    svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << rx << "\" cy=\"" << ry
        << "\" r=\"11\" fill=\"none\" stroke=\"#fbbf24\" stroke-width=\"1.6\" "
           "stroke-dasharray=\"3 2\"/>\n";
    svg << "    <polygon points=\"" << rx << ',' << (ry - 7.5) << ' ' << (rx + 7.0) << ','
        << (ry + 5.5) << ' ' << (rx - 7.0) << ',' << (ry + 5.5)
        << "\" fill=\"#f59e0b\" stroke=\"#020617\" stroke-width=\"1.2\"/>\n";
    svg << "    <text x=\"" << rx << "\" y=\"" << (ry + 3.5)
        << "\" text-anchor=\"middle\" fill=\"#020617\" font-family=\"monospace\" "
           "font-size=\"8.5\" font-weight=\"bold\">!</text>\n";

    std::ostringstream pill;
    pill << "POP-UP " << evt.threat_id << " · REPLAN " << std::fixed << std::setprecision(2)
         << (static_cast<double>(evt.replan_runtime_us) / 1000.0) << "ms";
    const std::string pill_s = pill.str();
    const int pw = static_cast<int>(pill_s.size()) * 6 + 12;
    const double px = std::clamp(rx - static_cast<double>(pw) * 0.5, 4.0,
                                 static_cast<double>(map_w - pw - 4));
    const double py = std::clamp(ry - 27.0, 4.0, static_cast<double>(map_h - 18));
    svg << "    <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << pw
        << "\" height=\"15\" rx=\"3\" fill=\"#1c1917\" fill-opacity=\"0.92\" stroke=\"#f59e0b\" "
           "stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << (px + 6.0) << "\" y=\"" << (py + 10.8)
        << "\" fill=\"#fde68a\" font-family=\"monospace\" font-size=\"9.2\" font-weight=\"bold\">"
        << xml_escape(pill_s) << "</text>\n";
  }

  render_waypoint_markers(svg, sim.requested_waypoints, cell_px);
  svg << "  </g>\n";

  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px, flight_profile);

  // Footer legend
  const int ly = map_origin_y + map_h + 30;
  svg << "  <g font-family=\"monospace\" font-size=\"10.5\" fill=\"#cbd5e1\">\n"
      << "    <line x1=\"24\" y1=\"" << (ly - 4) << "\" x2=\"48\" y2=\"" << (ly - 4)
      << "\" stroke=\"#c084fc\" stroke-width=\"2.4\" stroke-dasharray=\"5 3\"/>\n"
      << "    <text x=\"54\" y=\"" << ly << "\">Pre-Flight Plan</text>\n"
      << "    <line x1=\"180\" y1=\"" << (ly - 4) << "\" x2=\"204\" y2=\"" << (ly - 4)
      << "\" stroke=\"#34d399\" stroke-width=\"3\"/>\n"
      << "    <text x=\"210\" y=\"" << ly << "\">Live Replanned Route</text>\n"
      << "    <polygon points=\"368," << (ly - 10) << " 374," << (ly + 1) << " 362," << (ly + 1)
      << "\" fill=\"#f59e0b\"/>\n"
      << "    <text x=\"380\" y=\"" << ly << "\">Pop-Up SAM Alert &amp; Onboard Replan</text>\n"
      << "    <rect x=\"642\" y=\"" << (ly - 10)
      << "\" width=\"12\" height=\"12\" fill=\"url(#shadowHatch)\" stroke=\"#38bdf8\" "
         "stroke-opacity=\"0.4\"/>\n"
      << "    <text x=\"659\" y=\"" << ly << "\">Radar Shadow</text>\n"
      << "  </g>\n";

  svg << "</svg>\n";
  return svg.str();
}

bool SvgExporter::write_simulation_to_file(const std::string& path,
                                           const SimulationResult& sim,
                                           std::string_view title,
                                           int cell_px,
                                           const FlightProfile& flight_profile) {
  return write_string_file(path, to_simulation_svg(sim, title, cell_px, flight_profile));
}

}  // namespace uav_planner
