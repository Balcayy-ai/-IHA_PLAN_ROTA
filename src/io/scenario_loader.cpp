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
  std::vector<ThreatSource> threats;
  int clearance = 0;
  double default_risk_weight = 3.0;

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
      clearance,
      default_risk_weight,
  };
}

}  // namespace uav_planner
