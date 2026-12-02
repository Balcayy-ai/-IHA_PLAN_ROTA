#include "uav_planner/app/engine_rpc.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/path_smoother.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/io/mini_json.hpp"
#include "uav_planner/io/scenario_loader.hpp"
#include "uav_planner/io/svg_exporter.hpp"
#include "uav_planner/sim/mission_simulator.hpp"
#include "uav_planner/version.hpp"

namespace uav_planner {

namespace {

constexpr double kPi = 3.14159265358979323846;

void write_pos_array(std::ostringstream& out, const std::vector<GridPos>& pts) {
  out << '[';
  for (std::size_t i = 0; i < pts.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    out << "{\"x\":" << pts[i].x << ",\"y\":" << pts[i].y << '}';
  }
  out << ']';
}

void write_threat_obj(std::ostringstream& out, const ThreatSource& t) {
  out << "{\"id\":\"" << json_escape_string(t.id) << "\",\"x\":" << t.center.x
      << ",\"y\":" << t.center.y << ",\"radius\":" << t.radius
      << ",\"intensity\":" << t.peak_intensity << ",\"falloff\":\"" << to_string(t.falloff)
      << "\",\"masked\":" << (t.terrain_masked ? "true" : "false") << '}';
}

void write_radar_polygon(std::ostringstream& out, const GridMap& map, const ThreatSource& t) {
  constexpr int kRays = 180;
  const double cx = static_cast<double>(t.center.x) + 0.5;
  const double cy = static_cast<double>(t.center.y) + 0.5;
  const double max_r = std::max(0.5, t.radius);

  out << "{\"id\":\"" << json_escape_string(t.id) << "\",\"x\":" << t.center.x
      << ",\"y\":" << t.center.y << ",\"radius\":" << t.radius
      << ",\"intensity\":" << t.peak_intensity << ",\"masked\":"
      << (t.terrain_masked ? "true" : "false") << ",\"poly\":[";
  for (int i = 0; i < kRays; ++i) {
    const double angle = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kRays);
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);
    double hit_r = max_r;
    if (t.terrain_masked) {
      constexpr double kStep = 0.25;
      for (double r = 0.6; r <= max_r; r += kStep) {
        const int gx = static_cast<int>(std::floor(cx + dx * r));
        const int gy = static_cast<int>(std::floor(cy + dy * r));
        if (!map.is_in_bounds({gx, gy})) {
          hit_r = r;
          break;
        }
        if ((gx != t.center.x || gy != t.center.y) &&
            map.at({gx, gy}).type == CellType::NoFlyZone) {
          hit_r = r;
          break;
        }
      }
    }
    if (i > 0) {
      out << ',';
    }
    out << '[' << std::fixed << std::setprecision(2) << (cx + dx * hit_r) << ','
        << (cy + dy * hit_r) << ']';
  }
  out << "]}";
}

void write_map_geometry(std::ostringstream& out, const GridMap& map) {
  std::vector<GridPos> nfz_cells;
  std::vector<GridPos> buffer_cells;
  out << "\"width\":" << map.width() << ",\"height\":" << map.height()
      << ",\"max_elevation\":" << std::fixed << std::setprecision(1) << map.max_elevation()
      << ",\"elevation\":[";

  const std::size_t total = map.cell_count();
  std::size_t idx = 0;
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      const Cell& c = map.at({x, y});
      if (c.type == CellType::NoFlyZone) {
        nfz_cells.push_back({x, y});
      } else if (c.type == CellType::SafetyBuffer) {
        buffer_cells.push_back({x, y});
      }
      if (idx++ > 0) {
        out << ',';
      }
      out << static_cast<int>(std::round(c.elevation_m));
    }
  }
  (void)total;
  out << "],\"nfz_cells\":";
  write_pos_array(out, nfz_cells);
  out << ",\"buffer_cells\":";
  write_pos_array(out, buffer_cells);
  out << ",\"radar_polygons\":[";
  for (std::size_t i = 0; i < map.threats().size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    write_radar_polygon(out, map, map.threats()[i]);
  }
  out << ']';
}

void write_telemetry_obj(std::ostringstream& out, const FlightTelemetry& t) {
  out << std::fixed << std::setprecision(3) << "{\"distance_km\":" << t.distance_km
      << ",\"smoothed_distance_km\":" << t.smoothed_distance_km
      << ",\"flight_time_sec\":" << t.flight_time_sec << ",\"ete\":\"" << t.format_ete()
      << "\",\"fuel_used_kg\":" << t.fuel_used_kg
      << ",\"fuel_remaining_pct\":" << t.fuel_remaining_pct
      << ",\"survival_probability_pct\":" << t.survival_probability_pct
      << ",\"exposed_path_pct\":" << t.exposed_path_pct
      << ",\"max_elevation_m\":" << t.max_elevation_m << '}';
}

void write_scenario_spec(std::ostringstream& out, const MissionScenario& sc) {
  out << "{\"name\":\"" << json_escape_string(sc.name) << "\",\"description\":\""
      << json_escape_string(sc.description) << "\",\"width\":" << sc.map.width()
      << ",\"height\":" << sc.map.height() << ",\"clearance\":" << sc.obstacle_clearance
      << ",\"default_risk_weight\":" << sc.default_risk_weight << ",\"flight_profile\":{"
      << "\"cell_size_m\":" << sc.flight_profile.cell_size_m
      << ",\"cruise_speed_mps\":" << sc.flight_profile.cruise_speed_mps
      << ",\"survival_alpha\":" << sc.flight_profile.survival_alpha
      << ",\"fuel_capacity_kg\":" << sc.flight_profile.fuel_capacity_kg
      << ",\"fuel_burn_kg_per_km\":" << sc.flight_profile.fuel_burn_kg_per_km
      << ",\"wind_vx\":" << sc.flight_profile.wind.vx_mps
      << ",\"wind_vy\":" << sc.flight_profile.wind.vy_mps << "},\"waypoints\":";
  write_pos_array(out, sc.waypoints);

  out << ",\"nfz_rects\":[";
  for (std::size_t i = 0; i < sc.nfz_rects.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    const auto& r = sc.nfz_rects[i];
    out << "{\"x_min\":" << r.x_min << ",\"y_min\":" << r.y_min << ",\"x_max\":" << r.x_max
        << ",\"y_max\":" << r.y_max << '}';
  }
  out << "],\"nfz_circles\":[";
  for (std::size_t i = 0; i < sc.nfz_circles.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    const auto& c = sc.nfz_circles[i];
    out << "{\"x\":" << c.center.x << ",\"y\":" << c.center.y << ",\"radius\":" << c.radius << '}';
  }
  out << "],\"elevation_hills\":[";
  for (std::size_t i = 0; i < sc.elevation_hills.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    const auto& h = sc.elevation_hills[i];
    out << "{\"x\":" << h.center.x << ",\"y\":" << h.center.y << ",\"radius\":" << h.radius
        << ",\"peak_m\":" << h.peak_m << ",\"climb_cost\":" << h.climb_cost
        << ",\"ceiling_nfz_m\":" << h.ceiling_nfz_m << '}';
  }
  out << "],\"elevation_ridges\":[";
  for (std::size_t i = 0; i < sc.elevation_ridges.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    const auto& r = sc.elevation_ridges[i];
    out << "{\"x1\":" << r.p1.x << ",\"y1\":" << r.p1.y << ",\"x2\":" << r.p2.x
        << ",\"y2\":" << r.p2.y << ",\"width\":" << r.width << ",\"peak_m\":" << r.peak_m
        << ",\"climb_cost\":" << r.climb_cost << ",\"ceiling_nfz_m\":" << r.ceiling_nfz_m << '}';
  }
  out << "],\"threats\":[";
  for (std::size_t i = 0; i < sc.map.threats().size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    write_threat_obj(out, sc.map.threats()[i]);
  }
  out << "],\"popup_threats\":[";
  for (std::size_t i = 0; i < sc.popup_threats.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    out << "{\"trigger\":" << sc.popup_threats[i].trigger_progress_ratio << ",\"threat\":";
    write_threat_obj(out, sc.popup_threats[i].threat);
    out << '}';
  }
  out << "]}";
}

struct ParsedScene {
  std::string name{"Interactive Tactical Mission"};
  GridMap map{1, 1};
  std::vector<GridPos> waypoints;
  std::vector<PopupThreatEvent> popup_threats;
  FlightProfile flight_profile{};
};

ThreatSource parse_threat_json(const JsonValue& j) {
  ThreatSource t;
  t.id = j.contains("id") ? j.at("id").as_string_or("SAM") : "SAM";
  t.center.x = j.at("x").as_int();
  t.center.y = j.at("y").as_int();
  t.radius = j.at("radius").as_double(6.0);
  t.peak_intensity = j.at("intensity").as_double(5.0);
  if (const auto* f = j.find("falloff"); f != nullptr && f->is_string()) {
    if (const auto parsed = parse_threat_falloff(f->as_string()); parsed.has_value()) {
      t.falloff = *parsed;
    }
  }
  if (const auto* m = j.find("masked"); m != nullptr) {
    t.terrain_masked = m->as_bool(false);
  }
  return t;
}

ParsedScene build_scene_from_json(const JsonValue& scene) {
  const int width = std::clamp(scene.at("width").as_int(48), 2, 500);
  const int height = std::clamp(scene.at("height").as_int(28), 2, 500);

  ParsedScene out;
  out.name = scene.contains("name") ? scene.at("name").as_string_or(out.name) : out.name;
  out.map = GridMap(width, height);

  if (const auto* fp = scene.find("flight_profile"); fp != nullptr && fp->is_object()) {
    if (const auto* v = fp->find("cell_size_m")) {
      out.flight_profile.cell_size_m = std::max(10.0, v->as_double(250.0));
    }
    if (const auto* v = fp->find("cruise_speed_mps")) {
      out.flight_profile.cruise_speed_mps = std::max(10.0, v->as_double(45.0));
    }
    if (const auto* v = fp->find("survival_alpha")) {
      out.flight_profile.survival_alpha = std::max(0.0, v->as_double(0.08));
    }
    if (const auto* v = fp->find("fuel_capacity_kg")) {
      out.flight_profile.fuel_capacity_kg = std::max(1.0, v->as_double(20.0));
    }
    if (const auto* v = fp->find("fuel_burn_kg_per_km")) {
      out.flight_profile.fuel_burn_kg_per_km = std::max(0.0, v->as_double(0.18));
    }
    if (const auto* v = fp->find("wind_vx")) {
      out.flight_profile.wind.vx_mps = v->as_double(0.0);
    }
    if (const auto* v = fp->find("wind_vy")) {
      out.flight_profile.wind.vy_mps = v->as_double(0.0);
    }
  }

  if (const auto* hills = scene.find("elevation_hills"); hills != nullptr && hills->is_array()) {
    for (const auto& h : hills->as_array()) {
      out.map.add_elevation_hill(
          {h.at("x").as_int(), h.at("y").as_int()}, h.at("radius").as_double(5.0),
          h.at("peak_m").as_double(1200.0),
          h.contains("climb_cost") ? h.at("climb_cost").as_double(0.15) : 0.15,
          h.contains("ceiling_nfz_m") ? h.at("ceiling_nfz_m").as_double(0.0) : 0.0);
    }
  }

  if (const auto* ridges = scene.find("elevation_ridges");
      ridges != nullptr && ridges->is_array()) {
    for (const auto& r : ridges->as_array()) {
      out.map.add_elevation_ridge(
          {r.at("x1").as_int(), r.at("y1").as_int()}, {r.at("x2").as_int(), r.at("y2").as_int()},
          r.at("width").as_double(2.5), r.at("peak_m").as_double(2400.0),
          r.contains("climb_cost") ? r.at("climb_cost").as_double(0.20) : 0.20,
          r.contains("ceiling_nfz_m") ? r.at("ceiling_nfz_m").as_double(2050.0) : 2050.0);
    }
  }

  if (const auto* rects = scene.find("nfz_rects"); rects != nullptr && rects->is_array()) {
    for (const auto& r : rects->as_array()) {
      out.map.add_no_fly_rect(r.at("x_min").as_int(), r.at("y_min").as_int(),
                              r.at("x_max").as_int(), r.at("y_max").as_int());
    }
  }

  if (const auto* circles = scene.find("nfz_circles"); circles != nullptr && circles->is_array()) {
    for (const auto& c : circles->as_array()) {
      out.map.add_no_fly_circle({c.at("x").as_int(), c.at("y").as_int()},
                                c.at("radius").as_double(1.5));
    }
  }

  if (const auto* painted = scene.find("nfz_cells"); painted != nullptr && painted->is_array()) {
    for (const auto& p : painted->as_array()) {
      out.map.set_no_fly({p.at("x").as_int(), p.at("y").as_int()});
    }
  }

  const int clearance =
      scene.contains("clearance") ? std::clamp(scene.at("clearance").as_int(0), 0, 5) : 0;
  if (clearance > 0) {
    out.map.inflate_obstacles(clearance);
  }

  if (const auto* threats = scene.find("threats"); threats != nullptr && threats->is_array()) {
    for (const auto& t : threats->as_array()) {
      out.map.add_threat(parse_threat_json(t));
    }
  }

  if (const auto* wps = scene.find("waypoints"); wps != nullptr && wps->is_array()) {
    for (const auto& wp : wps->as_array()) {
      out.waypoints.push_back({wp.at("x").as_int(), wp.at("y").as_int()});
    }
  }

  if (const auto* popups = scene.find("popup_threats"); popups != nullptr && popups->is_array()) {
    for (const auto& p : popups->as_array()) {
      PopupThreatEvent evt;
      evt.trigger_progress_ratio = std::clamp(p.at("trigger").as_double(0.32), 0.05, 0.90);
      evt.threat = parse_threat_json(p.at("threat"));
      out.popup_threats.push_back(std::move(evt));
    }
  }

  return out;
}

struct ParsedRunConfig {
  std::string algorithm{"astar"};
  PlanConfig plan_cfg{};
  bool smooth{true};
  bool compare{false};
};

ParsedRunConfig parse_run_config(const JsonValue* cfg_json, const FlightProfile& fp) {
  ParsedRunConfig rc;
  rc.plan_cfg.flight_profile = fp;
  if (cfg_json == nullptr || !cfg_json->is_object()) {
    return rc;
  }
  if (const auto* v = cfg_json->find("algorithm"); v != nullptr && v->is_string()) {
    rc.algorithm = v->as_string();
  }
  if (const auto* v = cfg_json->find("heuristic"); v != nullptr && v->is_string()) {
    if (const auto parsed = parse_heuristic(v->as_string()); parsed.has_value()) {
      rc.plan_cfg.heuristic = *parsed;
    }
  }
  if (const auto* v = cfg_json->find("movement"); v != nullptr && v->is_string()) {
    if (const auto parsed = parse_movement_model(v->as_string()); parsed.has_value()) {
      rc.plan_cfg.movement = *parsed;
    }
  }
  if (const auto* v = cfg_json->find("risk_weight")) {
    rc.plan_cfg.risk_weight = std::max(0.0, v->as_double(4.5));
  }
  if (const auto* v = cfg_json->find("heuristic_weight")) {
    rc.plan_cfg.heuristic_weight = std::max(1.0, v->as_double(1.0));
  }
  if (const auto* v = cfg_json->find("record_explored")) {
    rc.plan_cfg.record_explored = v->as_bool(false);
  }
  if (const auto* v = cfg_json->find("smooth")) {
    rc.smooth = v->as_bool(true);
  }
  if (const auto* v = cfg_json->find("compare")) {
    rc.compare = v->as_bool(false);
  }
  return rc;
}

std::unique_ptr<IPathPlanner> make_planner(std::string_view algo) {
  if (algo == "dijkstra") {
    return std::make_unique<DijkstraPlanner>();
  }
  return std::make_unique<AStarPlanner>();
}

}  // namespace

std::string EngineRpcServer::handle_request(std::string_view request_line) noexcept {
  std::string req_id = "null";
  try {
    const JsonValue req = JsonValue::parse(request_line);
    if (const auto* id_val = req.find("id"); id_val != nullptr) {
      if (id_val->is_string()) {
        req_id = "\"" + json_escape_string(id_val->as_string()) + "\"";
      } else if (id_val->is_number()) {
        req_id = std::to_string(id_val->as_int());
      }
    }

    const std::string cmd = req.at("cmd").as_string();
    std::ostringstream out;
    out << "{\"ok\":true,\"id\":" << req_id << ",\"result\":";

    if (cmd == "ping") {
      out << "{\"engine\":\"uav_planner_core\",\"version\":\"" << engine_version()
          << "\",\"cpp_standard\":\"C++20\"}";
    } else if (cmd == "list_scenarios") {
      const std::string dir = req.contains("dir") ? req.at("dir").as_string_or("scenarios")
                                                  : std::string("scenarios");
      std::vector<std::filesystem::path> files;
      if (std::filesystem::exists(dir) && std::filesystem::is_directory(dir)) {
        for (const auto& entry : std::filesystem::directory_iterator(dir)) {
          if (entry.is_regular_file() && entry.path().extension() == ".scenario") {
            files.push_back(entry.path());
          }
        }
      }
      std::sort(files.begin(), files.end());
      out << "{\"scenarios\":[";
      bool first = true;
      for (const auto& p : files) {
        try {
          const MissionScenario sc = ScenarioLoader::load_from_file(p.string());
          if (!first) {
            out << ',';
          }
          first = false;
          out << "{\"file\":\"" << json_escape_string(p.filename().string()) << "\",\"path\":\""
              << json_escape_string(p.string()) << "\",\"name\":\"" << json_escape_string(sc.name)
              << "\",\"description\":\"" << json_escape_string(sc.description)
              << "\",\"width\":" << sc.map.width() << ",\"height\":" << sc.map.height()
              << ",\"has_popups\":" << (!sc.popup_threats.empty() ? "true" : "false") << '}';
        } catch (...) {
          // Skip malformed scenario files in directory listing
        }
      }
      out << "]}";
    } else if (cmd == "load_scenario") {
      const std::string path = req.at("path").as_string();
      const MissionScenario sc = ScenarioLoader::load_from_file(path);
      out << "{\"scenario\":";
      write_scenario_spec(out, sc);
      out << '}';
    } else if (cmd == "plan") {
      const ParsedScene scene = build_scene_from_json(req.at("scene"));
      const ParsedRunConfig rc = parse_run_config(req.find("config"), scene.flight_profile);
      const auto planner = make_planner(rc.algorithm);

      const MissionResult mission = MissionPlanner::plan_mission(
          scene.map, scene.waypoints, *planner, rc.plan_cfg, rc.smooth);

      const FlightTelemetry tele = FlightTelemetry::compute(
          scene.map, mission.stitched_path, mission.geometric_distance, mission.smoothed_distance,
          mission.cumulative_risk, scene.flight_profile);

      std::vector<GridPos> explored;
      if (rc.plan_cfg.record_explored) {
        for (const auto& leg : mission.legs) {
          explored.insert(explored.end(), leg.explored_nodes.begin(), leg.explored_nodes.end());
        }
      }

      out << "{\"status\":\"" << to_string(mission.status) << "\",\"algorithm\":\""
          << json_escape_string(mission.algorithm_name) << "\",\"total_cost\":" << std::fixed
          << std::setprecision(4) << mission.total_cost
          << ",\"geometric_distance\":" << mission.geometric_distance
          << ",\"smoothed_distance\":" << mission.smoothed_distance
          << ",\"cumulative_risk\":" << mission.cumulative_risk
          << ",\"max_cell_risk\":" << mission.max_cell_risk
          << ",\"nodes_expanded\":" << mission.total_metrics.nodes_expanded
          << ",\"nodes_generated\":" << mission.total_metrics.nodes_generated
          << ",\"stale_pops\":" << mission.total_metrics.stale_pops
          << ",\"runtime_us\":" << mission.total_metrics.runtime_us << ",\"telemetry\":";
      write_telemetry_obj(out, tele);
      out << ",\"path\":";
      write_pos_array(out, mission.stitched_path);
      out << ",\"smoothed_path\":";
      write_pos_array(out, mission.smoothed_path);
      out << ",\"explored_nodes\":";
      write_pos_array(out, explored);
      out << ",\"map\":{";
      write_map_geometry(out, scene.map);
      out << '}';

      if (rc.compare && scene.waypoints.size() >= 2) {
        const auto cmp = MissionPlanner::compare_algorithms(
            scene.map, scene.waypoints.front(), scene.waypoints.back(), rc.plan_cfg);
        out << ",\"comparison\":[";
        for (std::size_t i = 0; i < cmp.size(); ++i) {
          if (i > 0) {
            out << ',';
          }
          const auto& r = cmp[i];
          out << "{\"algorithm\":\"" << json_escape_string(r.algorithm_name) << "\",\"status\":\""
              << to_string(r.status) << "\",\"total_cost\":" << r.total_cost
              << ",\"distance\":" << r.geometric_distance << ",\"risk\":" << r.cumulative_risk
              << ",\"nodes_expanded\":" << r.metrics.nodes_expanded
              << ",\"runtime_us\":" << r.metrics.runtime_us << '}';
        }
        out << ']';
      }
      out << '}';
    } else if (cmd == "simulate") {
      const ParsedScene scene = build_scene_from_json(req.at("scene"));
      const ParsedRunConfig rc = parse_run_config(req.find("config"), scene.flight_profile);
      const auto planner = make_planner(rc.algorithm);

      const SimulationResult sim = DynamicMissionSimulator::simulate(
          scene.map, scene.waypoints, scene.popup_threats, *planner, rc.plan_cfg);

      out << "{\"status\":\"" << to_string(sim.status) << "\",\"algorithm\":\""
          << json_escape_string(sim.algorithm_name)
          << "\",\"baseline_survive_pct\":" << std::fixed << std::setprecision(2)
          << sim.baseline_survive_without_replan_pct
          << ",\"cumulative_risk\":" << std::setprecision(4) << sim.cumulative_risk
          << ",\"nodes_expanded\":" << sim.total_nodes_expanded
          << ",\"runtime_us\":" << sim.total_compute_us << ",\"telemetry\":";
      write_telemetry_obj(out, sim.telemetry);
      out << ",\"initial_path\":";
      write_pos_array(out, sim.initial_path);
      out << ",\"flown_path\":";
      write_pos_array(out, sim.flown_path);
      out << ",\"smoothed_path\":";
      write_pos_array(out, sim.smoothed_flown_path);
      out << ",\"replan_events\":[";
      for (std::size_t i = 0; i < sim.replan_events.size(); ++i) {
        if (i > 0) {
          out << ',';
        }
        const auto& e = sim.replan_events[i];
        out << "{\"threat_id\":\"" << json_escape_string(e.threat_id)
            << "\",\"x\":" << e.uav_position.x << ",\"y\":" << e.uav_position.y
            << ",\"step_index\":" << e.step_index << ",\"runtime_us\":" << e.replan_runtime_us
            << ",\"nodes_expanded\":" << e.replan_nodes_expanded << '}';
      }
      out << "],\"map\":{";
      write_map_geometry(out, sim.final_map);
      out << "}}";
    } else if (cmd == "export_svg") {
      const std::string out_path = req.at("path").as_string();
      const std::string mode =
          req.contains("mode") ? req.at("mode").as_string_or("plan") : std::string("plan");
      const ParsedScene scene = build_scene_from_json(req.at("scene"));
      const ParsedRunConfig rc = parse_run_config(req.find("config"), scene.flight_profile);
      const auto planner = make_planner(rc.algorithm);

      bool ok = false;
      if (mode == "simulate") {
        const SimulationResult sim = DynamicMissionSimulator::simulate(
            scene.map, scene.waypoints, scene.popup_threats, *planner, rc.plan_cfg);
        ok = SvgExporter::write_simulation_to_file(out_path, sim, scene.name, 18,
                                                   scene.flight_profile);
      } else {
        const MissionResult mission = MissionPlanner::plan_mission(
            scene.map, scene.waypoints, *planner, rc.plan_cfg, rc.smooth);
        SvgExportOptions opts;
        opts.title = scene.name;
        opts.show_explored = rc.plan_cfg.record_explored;
        opts.flight_profile = scene.flight_profile;
        ok = SvgExporter::write_to_file(out_path, scene.map, mission, opts);
      }
      if (!ok) {
        throw std::runtime_error("Failed to write SVG file to: " + out_path);
      }
      out << "{\"exported\":true,\"path\":\"" << json_escape_string(out_path) << "\"}";
    } else {
      throw std::runtime_error("Unknown Engine RPC command: " + cmd);
    }

    out << '}';
    return out.str();
  } catch (const std::exception& ex) {
    return "{\"ok\":false,\"id\":" + req_id + ",\"error\":\"" + json_escape_string(ex.what()) +
           "\"}";
  }
}

int EngineRpcServer::run_stdio_loop(std::istream& in, std::ostream& out) {
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    out << handle_request(line) << '\n';
    out.flush();
  }
  return 0;
}

}  // namespace uav_planner
