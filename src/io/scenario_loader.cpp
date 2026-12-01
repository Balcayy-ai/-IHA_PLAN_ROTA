#include "uav_planner/io/scenario_loader.hpp"

#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace uav_planner {

namespace {

struct RectSpec {
  int x_min{0};
  int y_min{0};
  int x_max{0};
  int y_max{0};
};

struct CircleSpec {
  GridPos center{0, 0};
  double radius{0.0};
};

struct HillSpec {
  GridPos center{0, 0};
  double radius{0.0};
  double peak_m{0.0};
  double climb_cost{0.0};
  double ceiling_nfz_m{0.0};
};

struct RidgeSpec {
  GridPos p1{0, 0};
  GridPos p2{0, 0};
  double width{0.0};
  double peak_m{0.0};
  double climb_cost{0.0};
  double ceiling_nfz_m{0.0};
};

std::string trim(std::string_view view) {
  const std::size_t first = view.find_first_not_of(" \t\r\n");
  if (first == std::string_view::npos) {
    return {};
  }
  const std::size_t last = view.find_last_not_of(" \t\r\n");
  return std::string(view.substr(first, last - first + 1));
}

}  // namespace

MissionScenario ScenarioLoader::load_from_file(const std::string& path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open scenario file: " + path);
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return load_from_string(buffer.str());
}

MissionScenario ScenarioLoader::load_from_string(std::string_view content) {
  std::istringstream stream{std::string(content)};
  std::string raw_line;
  std::size_t line_no = 0;

  std::string name = "Unnamed Tactical Scenario";
  std::string description;
  std::optional<GridPos> map_size;
  std::optional<GridPos> start;
  std::optional<GridPos> goal;
  std::vector<GridPos> intermediate_waypoints;
  std::vector<RectSpec> nfz_rects;
  std::vector<CircleSpec> nfz_circles;
  std::vector<HillSpec> elevation_hills;
  std::vector<RidgeSpec> elevation_ridges;
  std::vector<ThreatSource> threats;
  std::vector<PopupThreatEvent> popup_threats;
  int clearance = 0;
  double default_risk_weight = 3.0;
  FlightProfile flight_profile{};

  while (std::getline(stream, raw_line)) {
    ++line_no;
    const std::size_t comment_pos = raw_line.find('#');
    const std::string line =
        trim(comment_pos == std::string::npos ? std::string_view(raw_line)
                                              : std::string_view(raw_line).substr(0, comment_pos));
    if (line.empty()) {
      continue;
    }

    std::istringstream tokens(line);
    std::string keyword;
    tokens >> keyword;

    if (keyword == "name") {
      std::string rest;
      std::getline(tokens, rest);
      name = trim(rest);
    } else if (keyword == "description") {
      std::string rest;
      std::getline(tokens, rest);
      description = trim(rest);
    } else if (keyword == "size") {
      int w = 0;
      int h = 0;
      if (!(tokens >> w >> h) || w <= 0 || h <= 0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'size <width> <height>' directive.");
      }
      map_size = GridPos{w, h};
    } else if (keyword == "clearance") {
      if (!(tokens >> clearance) || clearance < 0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'clearance <cells>' directive.");
      }
    } else if (keyword == "risk_weight") {
      if (!(tokens >> default_risk_weight) || default_risk_weight < 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'risk_weight <value>' directive.");
      }
    } else if (keyword == "cell_size_m") {
      if (!(tokens >> flight_profile.cell_size_m) || flight_profile.cell_size_m <= 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'cell_size_m <meters>' directive.");
      }
    } else if (keyword == "cruise_speed_mps") {
      if (!(tokens >> flight_profile.cruise_speed_mps) || flight_profile.cruise_speed_mps <= 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'cruise_speed_mps <mps>' directive.");
      }
    } else if (keyword == "survival_alpha") {
      if (!(tokens >> flight_profile.survival_alpha) || flight_profile.survival_alpha < 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'survival_alpha <val>' directive.");
      }
    } else if (keyword == "wind") {
      if (!(tokens >> flight_profile.wind.vx_mps >> flight_profile.wind.vy_mps)) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'wind <vx_mps> <vy_mps>' directive.");
      }
    } else if (keyword == "fuel_capacity_kg") {
      if (!(tokens >> flight_profile.fuel_capacity_kg) || flight_profile.fuel_capacity_kg <= 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'fuel_capacity_kg <kg>' directive.");
      }
    } else if (keyword == "fuel_burn_kg_per_km") {
      if (!(tokens >> flight_profile.fuel_burn_kg_per_km) ||
          flight_profile.fuel_burn_kg_per_km < 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'fuel_burn_kg_per_km <val>' directive.");
      }
    } else if (keyword == "popup_threat") {
      PopupThreatEvent evt;
      std::string falloff_str = "gaussian";
      if (!(tokens >> evt.trigger_progress_ratio >> evt.threat.id >> evt.threat.center.x >>
            evt.threat.center.y >> evt.threat.radius >> evt.threat.peak_intensity) ||
          evt.trigger_progress_ratio <= 0.0 || evt.trigger_progress_ratio >= 1.0) {
        throw std::runtime_error(
            "Line " + std::to_string(line_no) +
            ": invalid 'popup_threat <trigger_0..1> <id> <cx> <cy> <radius> <intensity> "
            "[falloff] [masked]'.");
      }
      if (tokens >> falloff_str) {
        const auto parsed = parse_threat_falloff(falloff_str);
        if (!parsed.has_value()) {
          throw std::runtime_error("Line " + std::to_string(line_no) +
                                   ": unknown popup threat falloff '" + falloff_str + "'.");
        }
        evt.threat.falloff = *parsed;
      }
      std::string mask_str;
      if (tokens >> mask_str) {
        if (mask_str == "masked" || mask_str == "los" || mask_str == "true") {
          evt.threat.terrain_masked = true;
        } else if (mask_str == "unmasked" || mask_str == "false") {
          evt.threat.terrain_masked = false;
        } else {
          throw std::runtime_error("Line " + std::to_string(line_no) +
                                   ": unknown popup threat mask mode '" + mask_str + "'.");
        }
      }
      popup_threats.push_back(std::move(evt));
    } else if (keyword == "elevation_hill") {
      HillSpec hill;
      if (!(tokens >> hill.center.x >> hill.center.y >> hill.radius >> hill.peak_m) ||
          hill.radius <= 0.0 || hill.peak_m < 0.0) {
        throw std::runtime_error(
            "Line " + std::to_string(line_no) +
            ": invalid 'elevation_hill <cx> <cy> <radius> <peak_m> [climb_cost] [ceiling_nfz_m]'.");
      }
      if (tokens >> hill.climb_cost) {
        tokens >> hill.ceiling_nfz_m;
      }
      elevation_hills.push_back(hill);
    } else if (keyword == "elevation_ridge") {
      RidgeSpec ridge;
      if (!(tokens >> ridge.p1.x >> ridge.p1.y >> ridge.p2.x >> ridge.p2.y >> ridge.width >>
            ridge.peak_m) ||
          ridge.width <= 0.0 || ridge.peak_m < 0.0) {
        throw std::runtime_error(
            "Line " + std::to_string(line_no) +
            ": invalid 'elevation_ridge <x1> <y1> <x2> <y2> <width> <peak_m> [climb_cost] "
            "[ceiling_nfz_m]'.");
      }
      if (tokens >> ridge.climb_cost) {
        tokens >> ridge.ceiling_nfz_m;
      }
      elevation_ridges.push_back(ridge);
    } else if (keyword == "start") {
      int x = 0;
      int y = 0;
      if (!(tokens >> x >> y)) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'start <x> <y>' directive.");
      }
      start = GridPos{x, y};
    } else if (keyword == "goal") {
      int x = 0;
      int y = 0;
      if (!(tokens >> x >> y)) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'goal <x> <y>' directive.");
      }
      goal = GridPos{x, y};
    } else if (keyword == "waypoint") {
      int x = 0;
      int y = 0;
      if (!(tokens >> x >> y)) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'waypoint <x> <y>' directive.");
      }
      intermediate_waypoints.push_back(GridPos{x, y});
    } else if (keyword == "nfz_rect") {
      RectSpec rect;
      if (!(tokens >> rect.x_min >> rect.y_min >> rect.x_max >> rect.y_max)) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'nfz_rect <x1> <y1> <x2> <y2>' directive.");
      }
      nfz_rects.push_back(rect);
    } else if (keyword == "nfz_circle") {
      CircleSpec circle;
      if (!(tokens >> circle.center.x >> circle.center.y >> circle.radius) || circle.radius < 0.0) {
        throw std::runtime_error("Line " + std::to_string(line_no) +
                                 ": invalid 'nfz_circle <cx> <cy> <radius>' directive.");
      }
      nfz_circles.push_back(circle);
    } else if (keyword == "threat") {
      ThreatSource src;
      std::string falloff_str = "gaussian";
      if (!(tokens >> src.id >> src.center.x >> src.center.y >> src.radius >> src.peak_intensity)) {
        throw std::runtime_error(
            "Line " + std::to_string(line_no) +
            ": invalid 'threat <id> <cx> <cy> <radius> <intensity> [falloff]' directive.");
      }
      if (tokens >> falloff_str) {
        const auto parsed = parse_threat_falloff(falloff_str);
        if (!parsed.has_value()) {
          throw std::runtime_error("Line " + std::to_string(line_no) +
                                   ": unknown threat falloff '" + falloff_str + "'.");
        }
        src.falloff = *parsed;
      }
      std::string mask_str;
      if (tokens >> mask_str) {
        if (mask_str == "masked" || mask_str == "los" || mask_str == "true") {
          src.terrain_masked = true;
        } else if (mask_str == "unmasked" || mask_str == "false") {
          src.terrain_masked = false;
        } else {
          throw std::runtime_error("Line " + std::to_string(line_no) +
                                   ": unknown threat mask mode '" + mask_str + "'.");
        }
      }
      threats.push_back(std::move(src));
    } else {
      throw std::runtime_error("Line " + std::to_string(line_no) + ": unknown directive '" +
                               keyword + "'.");
    }
  }

  if (!map_size.has_value()) {
    throw std::runtime_error("Scenario is missing required 'size <width> <height>' directive.");
  }
  if (!start.has_value()) {
    throw std::runtime_error("Scenario is missing required 'start <x> <y>' directive.");
  }
  if (!goal.has_value()) {
    throw std::runtime_error("Scenario is missing required 'goal <x> <y>' directive.");
  }

  GridMap map(map_size->x, map_size->y);
  for (const auto& hill : elevation_hills) {
    map.add_elevation_hill(hill.center, hill.radius, hill.peak_m, hill.climb_cost,
                           hill.ceiling_nfz_m);
  }
  for (const auto& ridge : elevation_ridges) {
    map.add_elevation_ridge(ridge.p1, ridge.p2, ridge.width, ridge.peak_m, ridge.climb_cost,
                            ridge.ceiling_nfz_m);
  }
  for (const auto& rect : nfz_rects) {
    map.add_no_fly_rect(rect.x_min, rect.y_min, rect.x_max, rect.y_max);
  }
  for (const auto& circle : nfz_circles) {
    map.add_no_fly_circle(circle.center, circle.radius);
  }
  if (clearance > 0) {
    map.inflate_obstacles(clearance);
  }
  for (auto& threat : threats) {
    map.add_threat(std::move(threat));
  }

  std::vector<GridPos> waypoints;
  waypoints.reserve(intermediate_waypoints.size() + 2);
  waypoints.push_back(*start);
  for (const GridPos& wp : intermediate_waypoints) {
    waypoints.push_back(wp);
  }
  waypoints.push_back(*goal);

  return MissionScenario{
      std::move(name),
      std::move(description),
      std::move(map),
      std::move(waypoints),
      std::move(popup_threats),
      clearance,
      default_risk_weight,
      flight_profile,
  };
}

}  // namespace uav_planner
