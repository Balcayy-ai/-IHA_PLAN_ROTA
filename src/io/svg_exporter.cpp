#include "uav_planner/io/svg_exporter.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>

namespace uav_planner {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Design Tokens — Neutral Obsidian / Palantir Blueprint / Anduril Lattice / Vercel Geist
constexpr const char* kCanvasBg = "#09090b";
constexpr const char* kSurface = "#111113";
constexpr const char* kBorderSubtle = "#27272a";
constexpr const char* kBorderStrong = "#3f3f46";
constexpr const char* kTextPrimary = "#fafafa";
constexpr const char* kTextSecondary = "#a1a1aa";
constexpr const char* kTextMuted = "#71717a";

constexpr const char* kIntentRoute = "#fafafa";
constexpr const char* kIntentPrimary = "#3b82f6";   // Blueprint Blue
constexpr const char* kIntentHostile = "#ef4444";   // Signal Vermilion
constexpr const char* kIntentAlert = "#f59e0b";     // Precision Amber
constexpr const char* kIntentSafe = "#10b981";      // Restrained Emerald
constexpr const char* kIntentPreflight = "#71717a"; // Muted Neutral

constexpr const char* kFontSans = "Inter, -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif";
constexpr const char* kFontMono = "'Geist Mono', 'JetBrains Mono', ui-monospace, SFMono-Regular, monospace";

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

/// Restrained monochrome graphite relief bands for topographic elevation.
const char* elevation_band_fill(double normalized_elev) {
  if (normalized_elev < 0.25) {
    return "#101114";
  }
  if (normalized_elev < 0.50) {
    return "#14161a";
  }
  if (normalized_elev < 0.75) {
    return "#191c22";
  }
  return "#20242c";
}

const char* survivability_color(double pct) {
  if (pct >= 88.0) {
    return kIntentSafe;
  }
  if (pct >= 65.0) {
    return kIntentAlert;
  }
  return kIntentHostile;
}

void write_svg_defs(std::ostringstream& svg) {
  svg << "  <defs>\n"
      << "    <pattern id=\"nfzHatch\" width=\"6\" height=\"6\" patternUnits=\"userSpaceOnUse\" "
         "patternTransform=\"rotate(45)\">\n"
      << "      <rect width=\"6\" height=\"6\" fill=\"#18181b\"/>\n"
      << "      <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"6\" stroke=\"#ef4444\" stroke-width=\"1.1\" "
         "stroke-opacity=\"0.55\"/>\n"
      << "    </pattern>\n"
      << "    <pattern id=\"bufferDots\" width=\"6\" height=\"6\" patternUnits=\"userSpaceOnUse\">\n"
      << "      <circle cx=\"3\" cy=\"3\" r=\"0.75\" fill=\"#f59e0b\" fill-opacity=\"0.28\"/>\n"
      << "    </pattern>\n"
      << "    <radialGradient id=\"radarDomeGrad\" cx=\"50%\" cy=\"50%\" r=\"50%\">\n"
      << "      <stop offset=\"0%\" stop-color=\"#ef4444\" stop-opacity=\"0.34\"/>\n"
      << "      <stop offset=\"55%\" stop-color=\"#ef4444\" stop-opacity=\"0.14\"/>\n"
      << "      <stop offset=\"100%\" stop-color=\"#ef4444\" stop-opacity=\"0.02\"/>\n"
      << "    </radialGradient>\n"
      << "    <radialGradient id=\"radarDomeSoft\" cx=\"50%\" cy=\"50%\" r=\"50%\">\n"
      << "      <stop offset=\"0%\" stop-color=\"#f59e0b\" stop-opacity=\"0.24\"/>\n"
      << "      <stop offset=\"60%\" stop-color=\"#f59e0b\" stop-opacity=\"0.09\"/>\n"
      << "      <stop offset=\"100%\" stop-color=\"#f59e0b\" stop-opacity=\"0.01\"/>\n"
      << "    </radialGradient>\n"
      << "  </defs>\n";
}

/// Computes a smooth 360-ray angular Line-of-Sight visibility polygon for a radar emitter.
/// When `terrain_masked` is true, each ray marches in sub-cell steps and stops cleanly at the
/// first NoFlyZone ridge cell, producing razor-sharp geometric radar shadows with zero pixelation.
std::string build_radar_visibility_polygon(const GridMap& map,
                                           const ThreatSource& threat,
                                           int cell_px) {
  constexpr int kRays = 240;
  const double cx_grid = static_cast<double>(threat.center.x) + 0.5;
  const double cy_grid = static_cast<double>(threat.center.y) + 0.5;
  const double max_r = std::max(0.5, threat.radius);

  std::ostringstream pts;
  pts << std::fixed << std::setprecision(1);

  for (int i = 0; i < kRays; ++i) {
    const double angle = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kRays);
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);

    double hit_r = max_r;
    if (threat.terrain_masked) {
      constexpr double kStep = 0.20;
      for (double r = 0.6; r <= max_r; r += kStep) {
        const int gx = static_cast<int>(std::floor(cx_grid + dx * r));
        const int gy = static_cast<int>(std::floor(cy_grid + dy * r));
        if (!map.is_in_bounds({gx, gy})) {
          hit_r = r;
          break;
        }
        if ((gx != threat.center.x || gy != threat.center.y) &&
            map.at({gx, gy}).type == CellType::NoFlyZone) {
          hit_r = r;
          break;
        }
      }
    }

    const double px = (cx_grid + dx * hit_r) * static_cast<double>(cell_px);
    const double py = (cy_grid + dy * hit_r) * static_cast<double>(cell_px);
    if (i > 0) {
      pts << ' ';
    }
    pts << px << ',' << py;
  }
  return pts.str();
}

/// Builds a smooth quadratic-Bezier filleted SVG path string from discrete waypoints.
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

/// Minimalist NATO/Lattice vector fixed-wing UAV marker (clean geometric silhouette, no glow).
void render_uav_icon(std::ostringstream& svg,
                     double cx,
                     double cy,
                     double heading_deg,
                     const std::string& color,
                     double scale = 1.0) {
  svg << "    <g transform=\"translate(" << std::fixed << std::setprecision(1) << cx << ',' << cy
      << ") rotate(" << heading_deg << ") scale(" << scale << ")\">\n"
      << "      <path d=\"M 10,0 L 2.5,-1.8 L -1,-10.5 L -2.8,-10.5 L -1,-1.8 L -7.5,-1.2 L "
         "-10.2,-4.8 L -11.5,-4.8 L -9.6,0 L -11.5,4.8 L -10.2,4.8 L -7.5,1.2 L -1,1.8 L "
         "-2.8,10.5 L -1,10.5 L 2.5,1.8 Z\" fill=\""
      << color << "\" stroke=\"#09090b\" stroke-width=\"1.2\" stroke-linejoin=\"round\"/>\n"
      << "    </g>\n";
}

void render_trajectory_accents(std::ostringstream& svg,
                               const std::vector<GridPos>& pts,
                               int cell_px,
                               const std::string& color,
                               bool draw_uav_aircraft) {
  if (pts.size() < 2) {
    return;
  }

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

  for (const double frac : {0.22, 0.78}) {
    const auto [cx, cy, ang] = sample_at(total_len * frac);
    svg << "    <g transform=\"translate(" << std::fixed << std::setprecision(1) << cx << ',' << cy
        << ") rotate(" << ang << ")\">\n"
        << "      <polygon points=\"4.5,0 -3.2,-3.2 -1.4,0 -3.2,3.2\" fill=\"" << color
        << "\" stroke=\"#09090b\" stroke-width=\"0.7\"/>\n"
        << "    </g>\n";
  }

  if (draw_uav_aircraft) {
    const auto [ux, uy, uang] = sample_at(total_len * 0.48);
    const double icon_scale = std::clamp(static_cast<double>(cell_px) / 16.5, 0.75, 1.05);
    render_uav_icon(svg, ux, uy, uang, color, icon_scale);
  }
}

void render_corner_fiducials(std::ostringstream& svg, int ox, int oy, int w, int h) {
  constexpr int kLen = 8;
  svg << "  <g stroke=\"" << kBorderStrong << "\" stroke-width=\"1.1\" fill=\"none\">\n"
      << "    <path d=\"M " << ox << ',' << (oy + kLen) << " L " << ox << ',' << oy << " L "
      << (ox + kLen) << ',' << oy << "\"/>\n"
      << "    <path d=\"M " << (ox + w - kLen) << ',' << oy << " L " << (ox + w) << ',' << oy
      << " L " << (ox + w) << ',' << (oy + kLen) << "\"/>\n"
      << "    <path d=\"M " << ox << ',' << (oy + h - kLen) << " L " << ox << ',' << (oy + h)
      << " L " << (ox + kLen) << ',' << (oy + h) << "\"/>\n"
      << "    <path d=\"M " << (ox + w - kLen) << ',' << (oy + h) << " L " << (ox + w) << ','
      << (oy + h) << " L " << (ox + w) << ',' << (oy + h - kLen) << "\"/>\n"
      << "  </g>\n";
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
  const int tick_cells =
      std::max(4, static_cast<int>(std::round(84.0 / static_cast<double>(cell_px))));

  svg << "  <g font-family=\"" << kFontMono << "\" font-size=\"9.5\" fill=\"" << kTextMuted
      << "\">\n";
  for (int x = 0; x <= map.width(); x += tick_cells) {
    const int px = origin_x + x * cell_px;
    const double km = static_cast<double>(x) * km_per_cell;
    svg << "    <line x1=\"" << px << "\" y1=\"" << (origin_y - 4) << "\" x2=\"" << px << "\" y2=\""
        << origin_y << "\" stroke=\"" << kBorderStrong << "\" stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << px << "\" y=\"" << (origin_y - 8) << "\" text-anchor=\"middle\">"
        << std::fixed << std::setprecision(1) << km << "km</text>\n";
  }
  for (int y = 0; y <= map.height(); y += tick_cells) {
    const int py = origin_y + y * cell_px;
    const double km = static_cast<double>(y) * km_per_cell;
    svg << "    <line x1=\"" << (origin_x - 4) << "\" y1=\"" << py << "\" x2=\"" << origin_x
        << "\" y2=\"" << py << "\" stroke=\"" << kBorderStrong << "\" stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << (origin_x - 8) << "\" y=\"" << (py + 3) << "\" text-anchor=\"end\">"
        << std::fixed << std::setprecision(1) << km << "</text>\n";
  }
  svg << "  </g>\n";

  // Crisp architectural North indicator (top-right inside map)
  const int comp_x = origin_x + map_w - 22;
  const int comp_y = origin_y + 22;
  svg << "  <g transform=\"translate(" << comp_x << ',' << comp_y << ")\">\n"
      << "    <rect x=\"-13\" y=\"-13\" width=\"26\" height=\"26\" rx=\"2\" fill=\"" << kCanvasBg
      << "\" fill-opacity=\"0.82\" stroke=\"" << kBorderSubtle << "\" stroke-width=\"1\"/>\n"
      << "    <polygon points=\"0,-7 3,4 0,1.8 -3,4\" fill=\"" << kTextPrimary << "\"/>\n"
      << "    <text x=\"0\" y=\"-8.2\" text-anchor=\"middle\" fill=\"" << kTextMuted
      << "\" font-family=\"" << kFontMono << "\" font-size=\"6.8\" font-weight=\"600\">N</text>\n"
      << "  </g>\n";

  // Ambient wind badge (clean monochrome surface, sharp 2px radius)
  if (!profile.wind.is_calm()) {
    const double w_deg = std::atan2(profile.wind.vy_mps, profile.wind.vx_mps) * (180.0 / kPi);
    const int wx = origin_x + map_w - 114;
    const int wy = origin_y + 9;
    svg << "  <g>\n"
        << "    <rect x=\"" << wx << "\" y=\"" << wy << "\" width=\"72\" height=\"26\" rx=\"2\" "
        << "fill=\"" << kCanvasBg << "\" fill-opacity=\"0.86\" stroke=\"" << kBorderSubtle
        << "\" stroke-width=\"1\"/>\n"
        << "    <text x=\"" << (wx + 6) << "\" y=\"" << (wy + 10) << "\" fill=\"" << kTextMuted
        << "\" font-family=\"" << kFontMono << "\" font-size=\"7.2\" font-weight=\"600\">WIND</text>\n"
        << "    <text x=\"" << (wx + 6) << "\" y=\"" << (wy + 21) << "\" fill=\"" << kTextPrimary
        << "\" font-family=\"" << kFontMono << "\" font-size=\"9.5\" font-weight=\"600\">"
        << std::fixed << std::setprecision(0) << profile.wind.speed_mps() << " m/s</text>\n"
        << "    <g transform=\"translate(" << (wx + 58) << ',' << (wy + 13) << ") rotate("
        << std::setprecision(1) << w_deg << ")\">\n"
        << "      <line x1=\"-6\" y1=\"0\" x2=\"5\" y2=\"0\" stroke=\"" << kTextSecondary
        << "\" stroke-width=\"1.4\"/>\n"
        << "      <polygon points=\"7,0 2,-3 3.2,0 2,3\" fill=\"" << kTextPrimary << "\"/>\n"
        << "    </g>\n"
        << "  </g>\n";
  }

  // Physical Scale Bar (bottom-right)
  const double bar_km = (map.width() * km_per_cell >= 8.0) ? 2.0 : 1.0;
  const int bar_px =
      static_cast<int>(std::round((bar_km / km_per_cell) * static_cast<double>(cell_px)));
  if (bar_px >= 24 && bar_px <= map_w / 3) {
    const int bx = origin_x + map_w - bar_px - 14;
    const int by = origin_y + map_h - 12;
    svg << "  <g>\n"
        << "    <rect x=\"" << (bx - 6) << "\" y=\"" << (by - 15) << "\" width=\"" << (bar_px + 12)
        << "\" height=\"20\" rx=\"2\" fill=\"" << kCanvasBg << "\" fill-opacity=\"0.84\" stroke=\""
        << kBorderSubtle << "\" stroke-width=\"0.9\"/>\n"
        << "    <line x1=\"" << bx << "\" y1=\"" << by << "\" x2=\"" << (bx + bar_px) << "\" y2=\""
        << by << "\" stroke=\"" << kTextSecondary << "\" stroke-width=\"1.5\"/>\n"
        << "    <line x1=\"" << bx << "\" y1=\"" << (by - 3.5) << "\" x2=\"" << bx << "\" y2=\""
        << (by + 1.5) << "\" stroke=\"" << kTextSecondary << "\" stroke-width=\"1.2\"/>\n"
        << "    <line x1=\"" << (bx + bar_px) << "\" y1=\"" << (by - 3.5) << "\" x2=\""
        << (bx + bar_px) << "\" y2=\"" << (by + 1.5) << "\" stroke=\"" << kTextSecondary
        << "\" stroke-width=\"1.2\"/>\n"
        << "    <text x=\"" << (bx + bar_px / 2) << "\" y=\"" << (by - 5)
        << "\" text-anchor=\"middle\" fill=\"" << kTextSecondary << "\" font-family=\"" << kFontMono
        << "\" font-size=\"8.5\">" << std::fixed << std::setprecision(1) << bar_km
        << " km</text>\n"
        << "  </g>\n";
  }

  render_corner_fiducials(svg, origin_x, origin_y, map_w, map_h);
}

void render_base_terrain_and_threats(std::ostringstream& svg,
                                     const GridMap& map,
                                     const std::vector<GridPos>& explored,
                                     int cell_px,
                                     bool show_explored,
                                     bool show_grid_lines,
                                     bool show_threat_rings,
                                     bool show_contours,
                                     const FlightProfile& profile,
                                     std::string_view clip_suffix = "") {
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const double max_elev = map.max_elevation();
  const bool has_terrain = max_elev > 1.0;

  const std::string clip_id =
      "mapClip_" + std::to_string(map_w) + "_" + std::to_string(map_h) + std::string(clip_suffix);
  svg << "    <clipPath id=\"" << clip_id << "\"><rect x=\"0\" y=\"0\" width=\"" << map_w
      << "\" height=\"" << map_h << "\" rx=\"2\"/></clipPath>\n";
  svg << "    <rect x=\"0\" y=\"0\" width=\"" << map_w << "\" height=\"" << map_h
      << "\" fill=\"#0c0c0f\" rx=\"2\"/>\n";

  svg << "    <g clip-path=\"url(#" << clip_id << ")\">\n";

  // 1. Subtle monochrome topographic relief + crisp hairline elevation contours
  if (has_terrain) {
    for (int y = 0; y < map.height(); ++y) {
      for (int x = 0; x < map.width(); ++x) {
        const double elev = map.elevation_at({x, y});
        if (elev > 180.0) {
          svg << "      <rect x=\"" << (x * cell_px) << "\" y=\"" << (y * cell_px) << "\" width=\""
              << cell_px << "\" height=\"" << cell_px << "\" fill=\""
              << elevation_band_fill(elev / max_elev) << "\"/>\n";
        }
      }
    }

    if (show_contours && cell_px >= 10) {
      constexpr double kContourStep = 400.0;
      svg << "      <g stroke=\"#52525b\" stroke-opacity=\"0.35\" stroke-width=\"0.75\">\n";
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

  // 2. Subtle architectural grid (hairline 0.5px, every 2 cells for airy precision)
  if (show_grid_lines && cell_px >= 9) {
    const int stride = (cell_px >= 14) ? 2 : 4;
    svg << "      <g stroke=\"#1f1f24\" stroke-width=\"0.6\">\n";
    for (int x = stride; x < map.width(); x += stride) {
      svg << "        <line x1=\"" << (x * cell_px) << "\" y1=\"0\" x2=\"" << (x * cell_px)
          << "\" y2=\"" << map_h << "\"/>\n";
    }
    for (int y = stride; y < map.height(); y += stride) {
      svg << "        <line x1=\"0\" y1=\"" << (y * cell_px) << "\" x2=\"" << map_w << "\" y2=\""
          << (y * cell_px) << "\"/>\n";
    }
    svg << "      </g>\n";
  }

  // 3. Explored search frontier (Blueprint Blue subtle footprint)
  if (show_explored && !explored.empty()) {
    svg << "      <g fill=\"" << kIntentPrimary << "\" fill-opacity=\"0.16\">\n";
    for (const GridPos& p : explored) {
      svg << "        <rect x=\"" << (p.x * cell_px) << "\" y=\"" << (p.y * cell_px)
          << "\" width=\"" << cell_px << "\" height=\"" << cell_px << "\"/>\n";
    }
    svg << "      </g>\n";
  }

  // 4. Smooth 360-ray Vector Radar Visibility Polygons (ZERO pixelated red squares!)
  if (show_threat_rings) {
    for (std::size_t idx = 0; idx < map.threats().size(); ++idx) {
      const ThreatSource& t = map.threats()[idx];
      const double cx = (static_cast<double>(t.center.x) + 0.5) * static_cast<double>(cell_px);
      const double cy = (static_cast<double>(t.center.y) + 0.5) * static_cast<double>(cell_px);
      const double r_px = t.radius * static_cast<double>(cell_px);
      const bool is_ew = (t.id.rfind("EW", 0) == 0 || t.id.rfind("JAM", 0) == 0);

      // Unique radial gradient centered exactly on emitter (cx, cy) with radius r_px
      const std::string grad_id =
          "radGrad_" + std::string(clip_suffix) + "_" + std::to_string(idx);
      const char* base_col = is_ew ? "#f59e0b" : "#ef4444";
      svg << "      <radialGradient id=\"" << grad_id << "\" gradientUnits=\"userSpaceOnUse\" "
          << "cx=\"" << std::fixed << std::setprecision(1) << cx << "\" cy=\"" << cy << "\" r=\""
          << r_px << "\">\n"
          << "        <stop offset=\"0%\" stop-color=\"" << base_col << "\" stop-opacity=\""
          << (is_ew ? "0.26" : "0.34") << "\"/>\n"
          << "        <stop offset=\"55%\" stop-color=\"" << base_col << "\" stop-opacity=\""
          << (is_ew ? "0.10" : "0.14") << "\"/>\n"
          << "        <stop offset=\"100%\" stop-color=\"" << base_col
          << "\" stop-opacity=\"0.01\"/>\n"
          << "      </radialGradient>\n";

      // Nominal circular range outline (shows where shadow voids are carved out behind ridges!)
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << r_px
          << "\" fill=\"none\" stroke=\"" << base_col
          << "\" stroke-width=\"0.9\" stroke-dasharray=\"4 4\" stroke-opacity=\"0.55\"/>\n";
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"" << (r_px * 0.52)
          << "\" fill=\"none\" stroke=\"" << base_col
          << "\" stroke-width=\"0.6\" stroke-dasharray=\"2 3\" stroke-opacity=\"0.38\"/>\n";

      // Exact LOS-clipped vector illumination polygon
      const std::string poly = build_radar_visibility_polygon(map, t, cell_px);
      svg << "      <polygon points=\"" << poly << "\" fill=\"url(#" << grad_id
          << ")\" stroke=\"" << base_col << "\" stroke-opacity=\"0.42\" stroke-width=\"0.9\"/>\n";
    }
  }

  // 5. No-Fly Zones (mountain peaks / restricted airspace) & subtle dotted safety buffer
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      const Cell& cell = map.at({x, y});
      const int px = x * cell_px;
      const int py = y * cell_px;
      if (cell.type == CellType::NoFlyZone) {
        svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px
            << "\" fill=\"url(#nfzHatch)\" stroke=\"#ef4444\" stroke-opacity=\"0.38\" "
               "stroke-width=\"0.55\"/>\n";
      } else if (cell.type == CellType::SafetyBuffer) {
        svg << "      <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << cell_px
            << "\" height=\"" << cell_px << "\" fill=\"url(#bufferDots)\"/>\n";
      }
    }
  }

  // 6. Clean Blueprint/Lattice emitter diamond markers & minimal monochrome callout tags
  if (show_threat_rings) {
    const double km_per_cell = profile.cell_size_m / 1000.0;
    for (const ThreatSource& t : map.threats()) {
      const double cx = (static_cast<double>(t.center.x) + 0.5) * static_cast<double>(cell_px);
      const double cy = (static_cast<double>(t.center.y) + 0.5) * static_cast<double>(cell_px);
      const bool is_ew = (t.id.rfind("EW", 0) == 0 || t.id.rfind("JAM", 0) == 0);
      const char* col = is_ew ? kIntentAlert : kIntentHostile;

      svg << "      <polygon points=\"" << std::fixed << std::setprecision(1) << cx << ','
          << (cy - 4.8) << ' ' << (cx + 4.8) << ',' << cy << ' ' << cx << ',' << (cy + 4.8) << ' '
          << (cx - 4.8) << ',' << cy << "\" fill=\"" << kCanvasBg << "\" stroke=\"" << col
          << "\" stroke-width=\"1.4\"/>\n";
      svg << "      <circle cx=\"" << cx << "\" cy=\"" << cy << "\" r=\"1.5\" fill=\"" << col
          << "\"/>\n";

      std::ostringstream tag;
      tag << t.id << "  " << std::fixed << std::setprecision(1) << (t.radius * km_per_cell) << "km";
      if (t.terrain_masked) {
        tag << " LOS";
      }
      const std::string tag_str = tag.str();
      const int pill_w = static_cast<int>(std::ceil(static_cast<double>(tag_str.size()) * 5.8)) + 12;
      const double tx = std::clamp(cx + 8.0, 4.0, static_cast<double>(map_w - pill_w - 4));
      const double ty = std::clamp(cy - 17.0, 4.0, static_cast<double>(map_h - 18));

      svg << "      <rect x=\"" << tx << "\" y=\"" << ty << "\" width=\"" << pill_w
          << "\" height=\"14\" rx=\"2\" fill=\"" << kCanvasBg << "\" fill-opacity=\"0.90\" "
          << "stroke=\"" << kBorderSubtle << "\" stroke-width=\"0.9\"/>\n";
      svg << "      <text x=\"" << (tx + 5.5) << "\" y=\"" << (ty + 10.0) << "\" fill=\""
          << kTextSecondary << "\" font-family=\"" << kFontMono
          << "\" font-size=\"8.8\" font-weight=\"500\">" << xml_escape(tag_str) << "</text>\n";
    }
  }

  svg << "    </g>\n";
  svg << "    <rect x=\"0\" y=\"0\" width=\"" << map_w << "\" height=\"" << map_h
      << "\" fill=\"none\" stroke=\"" << kBorderSubtle << "\" stroke-width=\"1.1\" rx=\"2\"/>\n";
}

void render_waypoint_markers(std::ostringstream& svg,
                             const std::vector<GridPos>& waypoints,
                             int cell_px) {
  const double r = std::max(6.0, static_cast<double>(cell_px) * 0.42);
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const double cx = (static_cast<double>(waypoints[i].x) + 0.5) * static_cast<double>(cell_px);
    const double cy = (static_cast<double>(waypoints[i].y) + 0.5) * static_cast<double>(cell_px);
    const char* stroke_col = kTextPrimary;
    std::string label = "W" + std::to_string(i);
    if (i == 0) {
      stroke_col = kIntentSafe;
      label = "S";
    } else if (i + 1 == waypoints.size()) {
      stroke_col = kIntentPrimary;
      label = "G";
    }
    svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << cx << "\" cy=\"" << cy
        << "\" r=\"" << r << "\" fill=\"" << kCanvasBg << "\" stroke=\"" << stroke_col
        << "\" stroke-width=\"1.8\"/>\n";
    svg << "    <text x=\"" << cx << "\" y=\"" << (cy + 3.2)
        << "\" text-anchor=\"middle\" fill=\"" << kTextPrimary << "\" font-family=\"" << kFontMono
        << "\" font-size=\"9\" font-weight=\"600\">" << label << "</text>\n";
  }
}

struct MetricItem {
  std::string label;
  std::string value;
  const char* color;
};

/// Single hairline-divided Linear/Geist telemetry ribbon (NO rainbow left-stripe boxes).
void render_telemetry_ribbon(std::ostringstream& svg,
                             int x,
                             int y,
                             int width,
                             const std::vector<MetricItem>& items) {
  if (items.empty()) {
    return;
  }
  const int height = 42;
  svg << "  <rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << width << "\" height=\"" << height
      << "\" rx=\"3\" fill=\"" << kSurface << "\" stroke=\"" << kBorderSubtle
      << "\" stroke-width=\"1\"/>\n";

  const double col_w = static_cast<double>(width) / static_cast<double>(items.size());
  for (std::size_t i = 0; i < items.size(); ++i) {
    const double cx = static_cast<double>(x) + static_cast<double>(i) * col_w;
    if (i > 0) {
      svg << "  <line x1=\"" << std::fixed << std::setprecision(1) << cx << "\" y1=\"" << (y + 8)
          << "\" x2=\"" << cx << "\" y2=\"" << (y + height - 8) << "\" stroke=\"" << kBorderSubtle
          << "\" stroke-width=\"1\"/>\n";
    }
    svg << "  <text x=\"" << (cx + 12.0) << "\" y=\"" << (y + 15) << "\" fill=\"" << kTextMuted
        << "\" font-family=\"" << kFontMono
        << "\" font-size=\"8.5\" font-weight=\"500\" letter-spacing=\"0.6\">"
        << xml_escape(items[i].label) << "</text>\n";
    svg << "  <text x=\"" << (cx + 12.0) << "\" y=\"" << (y + 32) << "\" fill=\"" << items[i].color
        << "\" font-family=\"" << kFontMono << "\" font-size=\"13\" font-weight=\"600\">"
        << xml_escape(items[i].value) << "</text>\n";
  }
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
  const int left_pad = 46;
  const int right_pad = 24;
  const int top_bar_h = 108;
  const int footer_h = 38;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(820, left_pad + map_w + right_pad);
  const int total_h = top_bar_h + map_h + footer_h + 14;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = top_bar_h;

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
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"" << kCanvasBg << "\"/>\n";

  // Clean Linear/Blueprint top header (title left, metadata right, 1px divider below)
  svg << "  <text x=\"24\" y=\"29\" fill=\"" << kTextPrimary << "\" font-family=\"" << kFontSans
      << "\" font-size=\"15.5\" font-weight=\"600\" letter-spacing=\"-0.2\">"
      << xml_escape(options.title) << "</text>\n";
  svg << "  <text x=\"" << (total_w - 24) << "\" y=\"29\" text-anchor=\"end\" fill=\"" << kTextMuted
      << "\" font-family=\"" << kFontMono << "\" font-size=\"10.5\">"
      << xml_escape(mission.algorithm_name) << "  /  " << map.width() << "×" << map.height()
      << " (" << std::fixed << std::setprecision(1)
      << (static_cast<double>(map.width()) * options.flight_profile.cell_size_m / 1000.0) << "×"
      << (static_cast<double>(map.height()) * options.flight_profile.cell_size_m / 1000.0)
      << " km)</text>\n";

  // Unified hairline telemetry ribbon
  if (mission.found()) {
    std::ostringstream dist_s, surv_s, exp_s, cpu_s, risk_s;
    dist_s << std::fixed << std::setprecision(2) << tele.smoothed_distance_km << " km";
    surv_s << std::fixed << std::setprecision(1) << tele.survival_probability_pct << '%';
    exp_s << mission.total_metrics.nodes_expanded;
    cpu_s << std::fixed << std::setprecision(2)
          << (static_cast<double>(mission.total_metrics.runtime_us) / 1000.0) << " ms";
    risk_s << std::fixed << std::setprecision(2) << mission.cumulative_risk;

    render_telemetry_ribbon(svg, 24, 42, total_w - 48,
                            {
                                {"DISTANCE", dist_s.str(), kTextPrimary},
                                {"FLIGHT TIME", tele.format_ete(), kTextPrimary},
                                {"P(SURVIVE)", surv_s.str(),
                                 survivability_color(tele.survival_probability_pct)},
                                {"CUMULATIVE RISK", risk_s.str(), kTextSecondary},
                                {"NODES EXPANDED", exp_s.str(), kTextPrimary},
                                {"SOLVE TIME", cpu_s.str(), kTextPrimary},
                            });
  }

  // Main map canvas
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, all_explored, cell_px, options.show_explored,
                                  options.show_grid_lines, options.show_threat_rings,
                                  options.show_contours, options.flight_profile, "single");

  // Discrete A* grid trace (subtle hairline)
  if (mission.stitched_path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"" << kIntentPrimary << "\" stroke-opacity=\""
        << (mission.smoothed_path.size() >= 2 ? "0.45" : "0.92") << "\" stroke-width=\""
        << (mission.smoothed_path.size() >= 2 ? "1.3" : "2.1")
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"";
    if (mission.smoothed_path.size() >= 2) {
      svg << " stroke-dasharray=\"2 3\"";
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

  // Crisp vector smoothed trajectory (sharp white/ice spline, zero neon blur)
  if (mission.smoothed_path.size() >= 2) {
    const std::string d_path = build_filleted_flight_path(mission.smoothed_path, cell_px);
    svg << "    <path d=\"" << d_path
        << "\" fill=\"none\" stroke=\"#09090b\" stroke-width=\"4.2\" stroke-linecap=\"round\" "
           "stroke-linejoin=\"round\" stroke-opacity=\"0.65\"/>\n";
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"" << kIntentRoute
        << "\" stroke-width=\"2.2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";

    for (std::size_t i = 1; i + 1 < mission.smoothed_path.size(); ++i) {
      const double px =
          (static_cast<double>(mission.smoothed_path[i].x) + 0.5) * static_cast<double>(cell_px);
      const double py =
          (static_cast<double>(mission.smoothed_path[i].y) + 0.5) * static_cast<double>(cell_px);
      svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << px << "\" cy=\"" << py
          << "\" r=\"2.4\" fill=\"" << kCanvasBg << "\" stroke=\"" << kTextPrimary
          << "\" stroke-width=\"1.2\"/>\n";
    }
    render_trajectory_accents(svg, mission.smoothed_path, cell_px, kIntentRoute, true);
  } else if (mission.stitched_path.size() >= 2) {
    render_trajectory_accents(svg, mission.stitched_path, cell_px, kIntentRoute, true);
  }

  render_waypoint_markers(svg, mission.requested_waypoints, cell_px);
  svg << "  </g>\n";

  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px,
                               options.flight_profile);

  // Clean hairline footer legend
  const int ly = map_origin_y + map_h + 24;
  svg << "  <g font-family=\"" << kFontMono << "\" font-size=\"10\" fill=\"" << kTextMuted
      << "\">\n"
      << "    <rect x=\"24\" y=\"" << (ly - 9)
      << "\" width=\"10\" height=\"10\" rx=\"1\" fill=\"url(#nfzHatch)\" stroke=\"#ef4444\" "
         "stroke-opacity=\"0.6\"/>\n"
      << "    <text x=\"40\" y=\"" << ly << "\">No-Fly Ridge</text>\n"
      << "    <circle cx=\"134\" cy=\"" << (ly - 4)
      << "\" r=\"5\" fill=\"#ef4444\" fill-opacity=\"0.35\" stroke=\"#ef4444\" "
         "stroke-width=\"0.9\"/>\n"
      << "    <text x=\"145\" y=\"" << ly << "\">LOS Radar Coverage</text>\n"
      << "    <line x1=\"278\" y1=\"" << (ly - 4) << "\" x2=\"298\" y2=\"" << (ly - 4)
      << "\" stroke=\"" << kIntentRoute << "\" stroke-width=\"2.2\"/>\n"
      << "    <text x=\"304\" y=\"" << ly << "\">Smoothed Flight Path</text>\n"
      << "    <line x1=\"446\" y1=\"" << (ly - 4) << "\" x2=\"466\" y2=\"" << (ly - 4)
      << "\" stroke=\"" << kIntentPrimary
      << "\" stroke-width=\"1.4\" stroke-dasharray=\"2 3\"/>\n"
      << "    <text x=\"472\" y=\"" << ly << "\">Optimal A* Grid</text>\n"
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
  const int left_pad = 44;
  const int right_pad = 24;
  const int gap = 46;
  const int header_h = 110;
  const int footer_h = 38;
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
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"" << kCanvasBg << "\"/>\n";

  // Clean architectural header
  svg << "  <text x=\"24\" y=\"30\" fill=\"" << kTextPrimary << "\" font-family=\"" << kFontSans
      << "\" font-size=\"15.5\" font-weight=\"600\" letter-spacing=\"-0.2\">" << xml_escape(title)
      << "</text>\n";
  std::ostringstream sub;
  sub << std::fixed << std::setprecision(2) << "Exact Optimal Cost Match  C* = " << right.total_cost
      << "  ·  " << right.algorithm_name << " prunes " << std::setprecision(1) << reduction
      << "% of search space (" << right.metrics.nodes_expanded << " vs "
      << left.metrics.nodes_expanded << " nodes)";
  svg << "  <text x=\"24\" y=\"49\" fill=\"" << kTextSecondary << "\" font-family=\"" << kFontMono
      << "\" font-size=\"10.5\">" << xml_escape(sub.str()) << "</text>\n";
  svg << "  <line x1=\"24\" y1=\"60\" x2=\"" << (total_w - 24) << "\" y2=\"60\" stroke=\""
      << kBorderSubtle << "\" stroke-width=\"1\"/>\n";

  const int left_x = left_pad;
  const int right_x = left_pad + panel_w + gap;

  auto draw_panel = [&](const PlanResult& res, int ox, const char* route_col,
                        std::string_view suffix) {
    std::ostringstream cap;
    cap << std::fixed << std::setprecision(2) << res.algorithm_name << "   |   C* = "
        << res.total_cost << "   |   Expanded: " << res.metrics.nodes_expanded << "   |   "
        << (static_cast<double>(res.metrics.runtime_us) / 1000.0) << " ms";
    svg << "  <text x=\"" << ox << "\" y=\"84\" fill=\"" << kTextPrimary << "\" font-family=\""
        << kFontMono << "\" font-size=\"11\" font-weight=\"600\">" << xml_escape(cap.str())
        << "</text>\n";

    svg << "  <g transform=\"translate(" << ox << ',' << header_h << ")\">\n";
    render_base_terrain_and_threats(svg, map, res.explored_nodes, cell_px, true, true, true, true,
                                    profile, suffix);
    if (res.path.size() >= 2) {
      svg << "    <polyline fill=\"none\" stroke=\"#09090b\" stroke-width=\"4.0\" "
             "stroke-linecap=\"round\" stroke-linejoin=\"round\" stroke-opacity=\"0.65\" points=\"";
      std::ostringstream pts;
      for (std::size_t i = 0; i < res.path.size(); ++i) {
        const double px = (static_cast<double>(res.path[i].x) + 0.5) * static_cast<double>(cell_px);
        const double py = (static_cast<double>(res.path[i].y) + 0.5) * static_cast<double>(cell_px);
        if (i > 0) {
          pts << ' ';
        }
        pts << std::fixed << std::setprecision(1) << px << ',' << py;
      }
      svg << pts.str() << "\"/>\n";
      svg << "    <polyline fill=\"none\" stroke=\"" << route_col
          << "\" stroke-width=\"2.2\" stroke-linecap=\"round\" stroke-linejoin=\"round\" points=\""
          << pts.str() << "\"/>\n";
      render_trajectory_accents(svg, res.path, cell_px, route_col, true);
    }
    render_waypoint_markers(svg, waypoints, cell_px);
    svg << "  </g>\n";
    render_km_rulers_and_compass(svg, map, ox, header_h, cell_px, profile);
  };

  draw_panel(left, left_x, kIntentAlert, "cmpL");
  draw_panel(right, right_x, kIntentRoute, "cmpR");

  const int fy = header_h + panel_h + 24;
  svg << "  <text x=\"" << left_pad << "\" y=\"" << fy << "\" fill=\"" << kTextMuted
      << "\" font-family=\"" << kFontMono
      << "\" font-size=\"10\">Blue footprint = expanded nodes · Smooth LOS radar domes active · "
         "Admissible Octile heuristic guarantees exact Dijkstra optimality.</text>\n";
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
  const int left_pad = 46;
  const int right_pad = 24;
  const int header_h = 74;
  const int card_h = 34 + static_cast<int>(profiles.size()) * 28 + 12;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(840, left_pad + map_w + right_pad);
  const int total_h = header_h + map_h + card_h + 26;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = header_h;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"" << kCanvasBg << "\"/>\n";

  // Clean header
  svg << "  <text x=\"24\" y=\"28\" fill=\"" << kTextPrimary << "\" font-family=\"" << kFontSans
      << "\" font-size=\"15.5\" font-weight=\"600\" letter-spacing=\"-0.2\">" << xml_escape(title)
      << "</text>\n";
  svg << "  <text x=\"24\" y=\"46\" fill=\"" << kTextMuted << "\" font-family=\"" << kFontMono
      << "\" font-size=\"10.2\">Multi-profile risk weight sweep  /  Distance vs Survivability "
         "trade-off</text>\n";

  // Map
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, {}, cell_px, false, true, true, true, flight_profile,
                                  "pareto");

  for (std::size_t idx = 0; idx < profiles.size(); ++idx) {
    const auto& item = profiles[idx];
    const auto& pts = item.smoothed_path.size() >= 2 ? item.smoothed_path : item.result.path;
    if (pts.size() < 2) {
      continue;
    }
    const std::string d_path = build_filleted_flight_path(pts, cell_px);
    svg << "    <path d=\"" << d_path
        << "\" fill=\"none\" stroke=\"#09090b\" stroke-width=\"4.0\" stroke-opacity=\"0.6\" "
           "stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"" << item.color
        << "\" stroke-width=\"" << (idx + 1 == profiles.size() ? "2.4" : "2.0")
        << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"";
    if (item.dashed) {
      svg << " stroke-dasharray=\"6 4\"";
    }
    svg << "/>\n";
    render_trajectory_accents(svg, pts, cell_px, item.color, idx + 1 == profiles.size());
  }

  render_waypoint_markers(svg, {start, goal}, cell_px);
  svg << "  </g>\n";
  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px, flight_profile);

  // Clean Geist/Blueprint tabular telemetry table below map
  const int card_y = map_origin_y + map_h + 14;
  svg << "  <rect x=\"24\" y=\"" << card_y << "\" width=\"" << (total_w - 48) << "\" height=\""
      << card_h << "\" rx=\"3\" fill=\"" << kSurface << "\" stroke=\"" << kBorderSubtle
      << "\" stroke-width=\"1\"/>\n";
  svg << "  <g font-family=\"" << kFontMono << "\" font-size=\"9.2\" fill=\"" << kTextMuted
      << "\" font-weight=\"600\" letter-spacing=\"0.5\">\n"
      << "    <text x=\"40\" y=\"" << (card_y + 21) << "\">PROFILE</text>\n"
      << "    <text x=\"260\" y=\"" << (card_y + 21) << "\">LAMBDA</text>\n"
      << "    <text x=\"345\" y=\"" << (card_y + 21) << "\">DISTANCE</text>\n"
      << "    <text x=\"448\" y=\"" << (card_y + 21) << "\">ETE</text>\n"
      << "    <text x=\"528\" y=\"" << (card_y + 21) << "\">CUM. RISK</text>\n"
      << "    <text x=\"632\" y=\"" << (card_y + 21) << "\">EXPOSED</text>\n"
      << "    <text x=\"728\" y=\"" << (card_y + 21) << "\">P(SURVIVE)</text>\n"
      << "  </g>\n";
  svg << "  <line x1=\"24\" y1=\"" << (card_y + 29) << "\" x2=\"" << (total_w - 24) << "\" y2=\""
      << (card_y + 29) << "\" stroke=\"" << kBorderSubtle << "\" stroke-width=\"1\"/>\n";

  for (std::size_t i = 0; i < profiles.size(); ++i) {
    const auto& item = profiles[i];
    const int ry = card_y + 50 + static_cast<int>(i) * 28;
    if (i > 0) {
      svg << "  <line x1=\"36\" y1=\"" << (ry - 18) << "\" x2=\"" << (total_w - 36) << "\" y2=\""
          << (ry - 18) << "\" stroke=\"" << kBorderSubtle
          << "\" stroke-opacity=\"0.55\" stroke-width=\"1\"/>\n";
    }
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

    svg << "  <line x1=\"40\" y1=\"" << (ry - 4) << "\" x2=\"60\" y2=\"" << (ry - 4)
        << "\" stroke=\"" << item.color << "\" stroke-width=\"2.4\"";
    if (item.dashed) {
      svg << " stroke-dasharray=\"4 3\"";
    }
    svg << "/>\n";

    svg << "  <g font-family=\"" << kFontMono << "\" font-size=\"11\" fill=\"" << kTextPrimary
        << "\">\n"
        << "    <text x=\"68\" y=\"" << ry << "\" font-weight=\"500\">" << xml_escape(item.label)
        << "</text>\n"
        << "    <text x=\"260\" y=\"" << ry << "\" fill=\"" << kTextSecondary << "\">" << std::fixed
        << std::setprecision(1) << item.risk_weight << "</text>\n"
        << "    <text x=\"345\" y=\"" << ry << "\">" << std::setprecision(2)
        << tele.smoothed_distance_km << " km</text>\n"
        << "    <text x=\"448\" y=\"" << ry << "\" fill=\"" << kTextSecondary << "\">"
        << tele.format_ete() << "</text>\n"
        << "    <text x=\"528\" y=\"" << ry << "\" fill=\"" << kTextSecondary << "\">"
        << std::setprecision(2) << item.result.cumulative_risk << "</text>\n"
        << "    <text x=\"632\" y=\"" << ry << "\" fill=\"" << kTextSecondary << "\">"
        << std::setprecision(1) << tele.exposed_path_pct << "%</text>\n"
        << "    <text x=\"728\" y=\"" << ry << "\" fill=\""
        << survivability_color(tele.survival_probability_pct) << "\" font-weight=\"600\">"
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
  const int left_pad = 46;
  const int right_pad = 24;
  const int top_bar_h = 108;
  const int footer_h = 40;
  const int map_w = map.width() * cell_px;
  const int map_h = map.height() * cell_px;
  const int total_w = std::max(860, left_pad + map_w + right_pad);
  const int total_h = top_bar_h + map_h + footer_h + 14;
  const int map_origin_x = left_pad + (total_w - left_pad - right_pad - map_w) / 2;
  const int map_origin_y = top_bar_h;

  std::ostringstream svg;
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << total_w << "\" height=\""
      << total_h << "\" viewBox=\"0 0 " << total_w << ' ' << total_h << "\">\n";
  write_svg_defs(svg);
  svg << "  <rect width=\"100%\" height=\"100%\" fill=\"" << kCanvasBg << "\"/>\n";

  // Clean header
  svg << "  <text x=\"24\" y=\"29\" fill=\"" << kTextPrimary << "\" font-family=\"" << kFontSans
      << "\" font-size=\"15.5\" font-weight=\"600\" letter-spacing=\"-0.2\">" << xml_escape(title)
      << "</text>\n";
  std::ostringstream sub;
  sub << std::fixed << std::setprecision(1) << sim.algorithm_name
      << "  ·  Blind P(survive) " << sim.baseline_survive_without_replan_pct
      << "% → Replanned " << sim.telemetry.survival_probability_pct << '%';
  svg << "  <text x=\"" << (total_w - 24) << "\" y=\"29\" text-anchor=\"end\" fill=\""
      << kTextSecondary << "\" font-family=\"" << kFontMono << "\" font-size=\"10.5\">"
      << xml_escape(sub.str()) << "</text>\n";

  if (sim.succeeded()) {
    std::ostringstream dist_s, fuel_s, surv_s, replan_s, blind_s;
    dist_s << std::fixed << std::setprecision(2) << sim.telemetry.smoothed_distance_km << " km";
    fuel_s << std::fixed << std::setprecision(1) << sim.telemetry.fuel_remaining_pct << '%';
    surv_s << std::fixed << std::setprecision(1) << sim.telemetry.survival_probability_pct << '%';
    blind_s << std::fixed << std::setprecision(1) << sim.baseline_survive_without_replan_pct << '%';
    const double replan_ms =
        sim.replan_events.empty()
            ? (static_cast<double>(sim.total_compute_us) / 1000.0)
            : (static_cast<double>(sim.replan_events.front().replan_runtime_us) / 1000.0);
    replan_s << std::fixed << std::setprecision(2) << replan_ms << " ms";

    render_telemetry_ribbon(svg, 24, 42, total_w - 48,
                            {
                                {"DISTANCE", dist_s.str(), kTextPrimary},
                                {"FLIGHT TIME", sim.telemetry.format_ete(), kTextPrimary},
                                {"FUEL REMAINING", fuel_s.str(), kTextPrimary},
                                {"BLIND P(SURV)", blind_s.str(), kIntentHostile},
                                {"REPLANNED P(SURV)", surv_s.str(),
                                 survivability_color(sim.telemetry.survival_probability_pct)},
                                {"REPLAN LATENCY", replan_s.str(), kTextPrimary},
                            });
  }

  // Map canvas
  svg << "  <g transform=\"translate(" << map_origin_x << ',' << map_origin_y << ")\">\n";
  render_base_terrain_and_threats(svg, map, {}, cell_px, false, true, true, true, flight_profile,
                                  "sim");

  // 1. Pre-flight route (muted neutral dashed vector)
  if (sim.initial_path.size() >= 2) {
    svg << "    <polyline fill=\"none\" stroke=\"" << kIntentPreflight
        << "\" stroke-opacity=\"0.85\" stroke-width=\"1.8\" stroke-dasharray=\"5 4\" "
           "stroke-linecap=\"round\" points=\"";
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

  // 2. Executed causal evasive trajectory (crisp white + emerald accent, zero glow)
  const auto& exec_pts =
      sim.smoothed_flown_path.size() >= 2 ? sim.smoothed_flown_path : sim.flown_path;
  if (exec_pts.size() >= 2) {
    const std::string d_path = build_filleted_flight_path(exec_pts, cell_px);
    svg << "    <path d=\"" << d_path
        << "\" fill=\"none\" stroke=\"#09090b\" stroke-width=\"4.2\" stroke-opacity=\"0.65\" "
           "stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
    svg << "    <path d=\"" << d_path << "\" fill=\"none\" stroke=\"" << kIntentSafe
        << "\" stroke-width=\"2.4\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
    render_trajectory_accents(svg, exec_pts, cell_px, kIntentSafe, true);
  }

  // 3. Pop-up threat detection alert marker
  for (const auto& evt : sim.replan_events) {
    const double rx = (static_cast<double>(evt.uav_position.x) + 0.5) * static_cast<double>(cell_px);
    const double ry = (static_cast<double>(evt.uav_position.y) + 0.5) * static_cast<double>(cell_px);
    svg << "    <circle cx=\"" << std::fixed << std::setprecision(1) << rx << "\" cy=\"" << ry
        << "\" r=\"10\" fill=\"none\" stroke=\"" << kIntentAlert
        << "\" stroke-width=\"1.2\" stroke-dasharray=\"3 2\"/>\n";
    svg << "    <polygon points=\"" << rx << ',' << (ry - 6.5) << ' ' << (rx + 6.2) << ','
        << (ry + 4.8) << ' ' << (rx - 6.2) << ',' << (ry + 4.8) << "\" fill=\"" << kIntentAlert
        << "\" stroke=\"" << kCanvasBg << "\" stroke-width=\"1.2\"/>\n";
    svg << "    <text x=\"" << rx << "\" y=\"" << (ry + 3.2)
        << "\" text-anchor=\"middle\" fill=\"" << kCanvasBg << "\" font-family=\"" << kFontMono
        << "\" font-size=\"8\" font-weight=\"700\">!</text>\n";

    std::ostringstream pill;
    pill << "POP-UP " << evt.threat_id << "  ·  REPLAN " << std::fixed << std::setprecision(2)
         << (static_cast<double>(evt.replan_runtime_us) / 1000.0) << "ms";
    const std::string pill_s = pill.str();
    const int pw = static_cast<int>(std::ceil(static_cast<double>(pill_s.size()) * 5.8)) + 14;
    const double px = std::clamp(rx - static_cast<double>(pw) * 0.5, 4.0,
                                 static_cast<double>(map_w - pw - 4));
    const double py = std::clamp(ry - 27.0, 4.0, static_cast<double>(map_h - 18));
    svg << "    <rect x=\"" << px << "\" y=\"" << py << "\" width=\"" << pw
        << "\" height=\"16\" rx=\"2\" fill=\"" << kCanvasBg << "\" fill-opacity=\"0.94\" stroke=\""
        << kIntentAlert << "\" stroke-width=\"1\"/>\n";
    svg << "    <text x=\"" << (px + 7.0) << "\" y=\"" << (py + 11.2) << "\" fill=\"" << kTextPrimary
        << "\" font-family=\"" << kFontMono << "\" font-size=\"9\" font-weight=\"600\">"
        << xml_escape(pill_s) << "</text>\n";
  }

  render_waypoint_markers(svg, sim.requested_waypoints, cell_px);
  svg << "  </g>\n";
  render_km_rulers_and_compass(svg, map, map_origin_x, map_origin_y, cell_px, flight_profile);

  // Clean footer legend
  const int ly = map_origin_y + map_h + 25;
  svg << "  <g font-family=\"" << kFontMono << "\" font-size=\"10\" fill=\"" << kTextMuted
      << "\">\n"
      << "    <line x1=\"24\" y1=\"" << (ly - 4) << "\" x2=\"44\" y2=\"" << (ly - 4)
      << "\" stroke=\"" << kIntentPreflight
      << "\" stroke-width=\"1.8\" stroke-dasharray=\"5 4\"/>\n"
      << "    <text x=\"50\" y=\"" << ly << "\">Pre-Flight Plan</text>\n"
      << "    <line x1=\"168\" y1=\"" << (ly - 4) << "\" x2=\"188\" y2=\"" << (ly - 4)
      << "\" stroke=\"" << kIntentSafe << "\" stroke-width=\"2.4\"/>\n"
      << "    <text x=\"194\" y=\"" << ly << "\">Causal Replanned Route</text>\n"
      << "    <polygon points=\"354," << (ly - 9) << " 359," << (ly + 1) << " 349," << (ly + 1)
      << "\" fill=\"" << kIntentAlert << "\"/>\n"
      << "    <text x=\"365\" y=\"" << ly << "\">Pop-Up Detection &amp; Replan Point</text>\n"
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
