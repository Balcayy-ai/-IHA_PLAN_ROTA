#include "uav_planner/io/json_exporter.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

namespace uav_planner {

namespace {

std::string json_escape(std::string_view text) {
  std::string out;
  out.reserve(text.size() + 4);
  for (const char ch : text) {
    switch (ch) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        out.push_back(ch);
        break;
    }
  }
  return out;
}

void write_pos_array(std::ostringstream& out, const std::vector<GridPos>& pts) {
  out << '[';
  for (std::size_t i = 0; i < pts.size(); ++i) {
    if (i > 0) {
      out << ", ";
    }
    out << "{\"x\": " << pts[i].x << ", \"y\": " << pts[i].y << '}';
  }
  out << ']';
}

}  // namespace

std::string JsonExporter::to_json(std::string_view scenario_name,
                                  const MissionResult& mission,
                                  double risk_weight,
                                  MovementModel movement,
                                  const FlightTelemetry* telemetry) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(4);
  out << "{\n";
  out << "  \"scenario\": \"" << json_escape(scenario_name) << "\",\n";
  out << "  \"algorithm\": \"" << json_escape(mission.algorithm_name) << "\",\n";
  out << "  \"status\": \"" << to_string(mission.status) << "\",\n";
  out << "  \"movement\": \"" << to_string(movement) << "\",\n";
  out << "  \"risk_weight\": " << risk_weight << ",\n";
  out << "  \"summary\": {\n";
  out << "    \"total_cost\": " << mission.total_cost << ",\n";
  out << "    \"geometric_distance\": " << mission.geometric_distance << ",\n";
  out << "    \"smoothed_distance\": " << mission.smoothed_distance << ",\n";
  out << "    \"cumulative_risk\": " << mission.cumulative_risk << ",\n";
  out << "    \"max_cell_risk\": " << mission.max_cell_risk << "\n";
  out << "  },\n";
  if (telemetry != nullptr) {
    out << "  \"telemetry\": {\n";
    out << "    \"distance_km\": " << telemetry->distance_km << ",\n";
    out << "    \"smoothed_distance_km\": " << telemetry->smoothed_distance_km << ",\n";
    out << "    \"flight_time_sec\": " << telemetry->flight_time_sec << ",\n";
    out << "    \"ete\": \"" << telemetry->format_ete() << "\",\n";
    out << "    \"fuel_used_kg\": " << telemetry->fuel_used_kg << ",\n";
    out << "    \"fuel_remaining_pct\": " << telemetry->fuel_remaining_pct << ",\n";
    out << "    \"survival_probability_pct\": " << telemetry->survival_probability_pct << ",\n";
    out << "    \"exposed_path_pct\": " << telemetry->exposed_path_pct << ",\n";
    out << "    \"max_elevation_m\": " << telemetry->max_elevation_m << "\n";
    out << "  },\n";
  }
  out << "  \"metrics\": {\n";
  out << "    \"nodes_expanded\": " << mission.total_metrics.nodes_expanded << ",\n";
  out << "    \"nodes_generated\": " << mission.total_metrics.nodes_generated << ",\n";
  out << "    \"stale_pops\": " << mission.total_metrics.stale_pops << ",\n";
  out << "    \"peak_open_set_size\": " << mission.total_metrics.peak_open_set_size << ",\n";
  out << "    \"runtime_us\": " << mission.total_metrics.runtime_us << "\n";
  out << "  },\n";
  out << "  \"waypoints\": ";
  write_pos_array(out, mission.requested_waypoints);
  out << ",\n";
  out << "  \"path\": ";
  write_pos_array(out, mission.stitched_path);
  out << ",\n";
  out << "  \"smoothed_path\": ";
  write_pos_array(out, mission.smoothed_path);
  out << "\n}\n";
  return out.str();
}

bool JsonExporter::write_to_file(const std::string& path,
                                 std::string_view scenario_name,
                                 const MissionResult& mission,
                                 double risk_weight,
                                 MovementModel movement,
                                 const FlightTelemetry* telemetry) {
  const std::filesystem::path fs_path(path);
  if (fs_path.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(fs_path.parent_path(), ec);
  }
  std::ofstream file(path);
  if (!file.is_open()) {
    return false;
  }
  file << to_json(scenario_name, mission, risk_weight, movement, telemetry);
  return file.good();
}

}  // namespace uav_planner
