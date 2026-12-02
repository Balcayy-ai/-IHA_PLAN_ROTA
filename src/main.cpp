#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/path_smoother.hpp"
#include "uav_planner/app/engine_rpc.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/io/json_exporter.hpp"
#include "uav_planner/io/scenario_loader.hpp"
#include "uav_planner/io/svg_exporter.hpp"
#include "uav_planner/io/terminal_visualizer.hpp"
#include "uav_planner/sim/mission_simulator.hpp"
#include "uav_planner/version.hpp"

namespace {

using namespace uav_planner;

struct CliOptions {
  std::string scenario_path;
  std::string algorithm{"astar"};
  HeuristicType heuristic{HeuristicType::Octile};
  MovementModel movement{MovementModel::EightWay};
  std::optional<double> risk_weight;
  double heuristic_weight{1.0};
  std::optional<int> clearance_override;
  bool smooth{false};
  bool show_explored{false};
  bool use_color{true};
  bool compare{false};
  bool benchmark{false};
  bool simulate{false};
  bool engine_rpc{false};
  std::vector<double> risk_sweep;
  std::string export_svg;
  std::string export_compare_svg;
  std::string export_pareto_svg;
  std::string export_sim_svg;
  std::string export_json;
  bool show_help{false};
  bool show_version{false};
};

void print_help(std::ostream& os) {
  os << "UAV Path Planning & Threat-Avoidance Engine v" << engine_version() << "\n\n"
     << "Usage:\n"
     << "  uav_planner_cli [options]\n\n"
     << "Options:\n"
     << "  --scenario <file>            Load tactical map scenario (.scenario)\n"
     << "  --algo <astar|dijkstra>      Path planning algorithm (default: astar)\n"
     << "  --heuristic <type>           octile | euclidean | manhattan | zero (default: octile)\n"
     << "  --movement <4-way|8-way>     Grid connectivity model (default: 8-way)\n"
     << "  --risk-weight <double>       Threat exposure penalty lambda >= 0\n"
     << "  --weight <double>            Weighted A* heuristic inflation w >= 1.0 (default: 1.0)\n"
     << "  --clearance <int>            Additional NFZ safety buffer inflation in cells\n"
     << "  --smooth                     Apply supercover Line-of-Sight trajectory smoothing\n"
     << "  --show-explored              Highlight expanded search nodes in map output\n"
     << "  --no-color                   Disable ANSI escape colors\n"
     << "  --compare                    Run Dijkstra vs A* vs Weighted A* comparison table\n"
     << "  --risk-sweep <w1,w2,...>     Run Pareto distance-vs-risk sweep over risk weights\n"
     << "  --benchmark                  Run multi-scale Big-O benchmark (25x25 to 500x500)\n"
     << "  --simulate                   Run closed-loop flight sim with mid-flight pop-up threats\n"
     << "  --engine-rpc                 Run persistent NDJSON RPC worker on stdin/stdout for GUI\n"
     << "  --export-svg <file>          Export tactical GCS vector SVG map\n"
     << "  --export-compare-svg <file>  Export side-by-side Dijkstra vs A* comparison SVG\n"
     << "  --export-pareto-svg <file>   Export 3-profile (Fast/Balanced/Stealth) overlay SVG\n"
     << "  --export-sim-svg <file>      Export closed-loop dynamic pop-up replanning SVG\n"
     << "  --export-json <file>         Export mission plan & telemetry as JSON\n"
     << "  --version                    Show engine version\n"
     << "  -h, --help                   Show this help message\n";
}

std::vector<double> parse_double_list(std::string_view csv) {
  std::vector<double> values;
  std::istringstream ss{std::string(csv)};
  std::string token;
  while (std::getline(ss, token, ',')) {
    if (!token.empty()) {
      values.push_back(std::stod(token));
    }
  }
  return values;
}

CliOptions parse_args(int argc, char* argv[]) {
  CliOptions opts;
  auto require_value = [&](int& i, std::string_view flag) -> std::string {
    if (i + 1 >= argc) {
      throw std::invalid_argument("Missing value for option: " + std::string(flag));
    }
    return argv[++i];
  };

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      opts.show_help = true;
    } else if (arg == "--version") {
      opts.show_version = true;
    } else if (arg == "--scenario") {
      opts.scenario_path = require_value(i, arg);
    } else if (arg == "--algo") {
      opts.algorithm = require_value(i, arg);
    } else if (arg == "--heuristic") {
      const auto h = parse_heuristic(require_value(i, arg));
      if (!h.has_value()) {
        throw std::invalid_argument("Unknown heuristic. Use octile, euclidean, manhattan, or zero.");
      }
      opts.heuristic = *h;
    } else if (arg == "--movement") {
      const auto m = parse_movement_model(require_value(i, arg));
      if (!m.has_value()) {
        throw std::invalid_argument("Unknown movement model. Use 4-way or 8-way.");
      }
      opts.movement = *m;
    } else if (arg == "--risk-weight") {
      opts.risk_weight = std::stod(require_value(i, arg));
    } else if (arg == "--weight") {
      opts.heuristic_weight = std::stod(require_value(i, arg));
    } else if (arg == "--clearance") {
      opts.clearance_override = std::stoi(require_value(i, arg));
    } else if (arg == "--smooth") {
      opts.smooth = true;
    } else if (arg == "--show-explored") {
      opts.show_explored = true;
    } else if (arg == "--no-color") {
      opts.use_color = false;
    } else if (arg == "--compare") {
      opts.compare = true;
    } else if (arg == "--benchmark") {
      opts.benchmark = true;
    } else if (arg == "--simulate") {
      opts.simulate = true;
    } else if (arg == "--engine-rpc") {
      opts.engine_rpc = true;
    } else if (arg == "--risk-sweep") {
      opts.risk_sweep = parse_double_list(require_value(i, arg));
    } else if (arg == "--export-svg") {
      opts.export_svg = require_value(i, arg);
    } else if (arg == "--export-compare-svg") {
      opts.export_compare_svg = require_value(i, arg);
    } else if (arg == "--export-pareto-svg") {
      opts.export_pareto_svg = require_value(i, arg);
    } else if (arg == "--export-sim-svg") {
      opts.export_sim_svg = require_value(i, arg);
      opts.simulate = true;
    } else if (arg == "--export-json") {
      opts.export_json = require_value(i, arg);
    } else {
      throw std::invalid_argument("Unknown option: " + std::string(arg));
    }
  }
  return opts;
}

MissionScenario build_default_demo_scenario() {
  constexpr std::string_view kDefault = R"(
name Built-in SAM Corridor Demo
description Default demonstration tactical map with NFZ ridge and layered radar threats
size 42 24
clearance 1
risk_weight 4.0
start 2 12
goal 39 12
nfz_rect 15 4 17 15
nfz_circle 29 14 2.5
threat SAM-NORTH 18 4 6.5 5.0 gaussian
threat RADAR-SOUTH 24 19 7.5 4.5 inverse_square
threat EW-MID 10 12 5.0 2.5 linear
)";
  return ScenarioLoader::load_from_string(kDefault);
}

GridMap build_benchmark_map(int n) {
  GridMap map(n, n);
  // Parametric obstacle ridges & threats scaled proportionally to grid size N x N
  map.add_no_fly_rect(n * 3 / 10, n / 8, n * 3 / 10 + std::max(1, n / 40), n * 5 / 8);
  map.add_no_fly_rect(n * 6 / 10, n * 3 / 8, n * 6 / 10 + std::max(1, n / 40), n * 7 / 8);
  map.add_no_fly_circle({n / 2, n / 2}, static_cast<double>(n) * 0.06);

  map.add_threat(ThreatSource{"SAM-1", {n * 3 / 10, n * 7 / 10}, static_cast<double>(n) * 0.16,
                              5.0, ThreatFalloff::Gaussian});
  map.add_threat(ThreatSource{"SAM-2", {n * 6 / 10, n * 3 / 10}, static_cast<double>(n) * 0.16,
                              5.0, ThreatFalloff::InverseSquare});
  map.add_threat(ThreatSource{"EW-3", {n * 45 / 100, n * 22 / 100}, static_cast<double>(n) * 0.12,
                              3.0, ThreatFalloff::Linear});
  return map;
}

void run_scaling_benchmark() {
  const std::vector<int> sizes{25, 50, 100, 200, 500};
  const DijkstraPlanner dijkstra;
  const AStarPlanner astar;

  std::cout << "=== Multi-Scale Big-O Scaling Benchmark (O(|V| log |V|) on 8-Way Tactical Grids) ===\n";
  std::cout << std::left << std::setw(12) << "Grid (|V|)" << std::right << std::setw(14)
            << "Dijkstra Exp" << std::setw(12) << "Dijk(ms)" << std::setw(13) << "A*(Oct) Exp"
            << std::setw(12) << "A*(ms)" << std::setw(12) << "Node Red." << std::setw(13)
            << "WA*(1.5) Exp" << std::setw(12) << "WA*(ms)" << std::setw(9) << "WA* C/C*" << '\n';
  std::cout << std::string(109, '-') << '\n';

  for (const int n : sizes) {
    const GridMap map = build_benchmark_map(n);
    const GridPos start{2, n / 2};
    const GridPos goal{n - 3, n / 2};
    const int runs = (n >= 500) ? 3 : 5;

    PlanConfig cfg;
    cfg.movement = MovementModel::EightWay;
    cfg.heuristic = HeuristicType::Octile;
    cfg.risk_weight = 3.0;

    PlanResult d_res;
    double d_total_us = 0.0;
    for (int r = 0; r < runs; ++r) {
      d_res = dijkstra.plan(map, start, goal, cfg);
      d_total_us += static_cast<double>(d_res.metrics.runtime_us);
    }

    PlanResult a_res;
    double a_total_us = 0.0;
    for (int r = 0; r < runs; ++r) {
      a_res = astar.plan(map, start, goal, cfg);
      a_total_us += static_cast<double>(a_res.metrics.runtime_us);
    }

    cfg.heuristic_weight = 1.5;
    PlanResult w_res;
    double w_total_us = 0.0;
    for (int r = 0; r < runs; ++r) {
      w_res = astar.plan(map, start, goal, cfg);
      w_total_us += static_cast<double>(w_res.metrics.runtime_us);
    }

    const double d_avg_ms = (d_total_us / static_cast<double>(runs)) / 1000.0;
    const double a_avg_ms = (a_total_us / static_cast<double>(runs)) / 1000.0;
    const double w_avg_ms = (w_total_us / static_cast<double>(runs)) / 1000.0;

    const double red =
        (d_res.metrics.nodes_expanded > 0)
            ? (100.0 * (1.0 - static_cast<double>(a_res.metrics.nodes_expanded) /
                                  static_cast<double>(d_res.metrics.nodes_expanded)))
            : 0.0;
    const double wa_ratio =
        (d_res.total_cost > 1e-9) ? (w_res.total_cost / d_res.total_cost) : 1.0;

    std::ostringstream grid_label;
    grid_label << n << 'x' << n;
    std::ostringstream red_label;
    red_label << std::fixed << std::setprecision(1) << red << '%';

    std::cout << std::left << std::setw(12) << grid_label.str() << std::right << std::setw(14)
              << d_res.metrics.nodes_expanded << std::fixed << std::setprecision(2) << std::setw(12)
              << d_avg_ms << std::setw(13) << a_res.metrics.nodes_expanded << std::setw(12)
              << a_avg_ms << std::setw(12) << red_label.str() << std::setw(13)
              << w_res.metrics.nodes_expanded << std::setw(12) << w_avg_ms << std::setprecision(3)
              << std::setw(9) << wa_ratio << '\n';
  }
}

}  // namespace

int main(int argc, char* argv[]) {
  try {
    const CliOptions opts = parse_args(argc, argv);

    if (opts.show_help) {
      print_help(std::cout);
      return 0;
    }
    if (opts.show_version) {
      std::cout << "uav_planner_cli v" << engine_version() << '\n';
      return 0;
    }
    if (opts.engine_rpc) {
      return EngineRpcServer::run_stdio_loop();
    }
    if (opts.benchmark) {
      run_scaling_benchmark();
      return 0;
    }

    MissionScenario scenario = opts.scenario_path.empty()
                                   ? build_default_demo_scenario()
                                   : ScenarioLoader::load_from_file(opts.scenario_path);

    if (opts.clearance_override.has_value() && *opts.clearance_override > 0) {
      scenario.map.inflate_obstacles(*opts.clearance_override);
    }

    const double effective_risk = opts.risk_weight.value_or(scenario.default_risk_weight);

    PlanConfig cfg;
    cfg.movement = opts.movement;
    cfg.heuristic = opts.heuristic;
    cfg.risk_weight = effective_risk;
    cfg.heuristic_weight = opts.heuristic_weight;
    cfg.record_explored = opts.show_explored || !opts.export_svg.empty();
    cfg.flight_profile = scenario.flight_profile;

    std::unique_ptr<IPathPlanner> planner;
    if (opts.algorithm == "dijkstra") {
      planner = std::make_unique<DijkstraPlanner>();
    } else if (opts.algorithm == "astar" || opts.algorithm == "a*") {
      planner = std::make_unique<AStarPlanner>();
    } else {
      throw std::invalid_argument("Unknown algorithm '" + opts.algorithm +
                                  "'. Use 'astar' or 'dijkstra'.");
    }

    std::cout << "Scenario: " << scenario.name << " (" << scenario.map.width() << 'x'
              << scenario.map.height() << ")\n";
    if (!scenario.description.empty()) {
      std::cout << "Notes   : " << scenario.description << '\n';
    }

    if (opts.simulate) {
      const SimulationResult sim = DynamicMissionSimulator::simulate(
          scenario.map, scenario.waypoints, scenario.popup_threats, *planner, cfg);

      std::cout << "=== Closed-Loop Flight Simulation Summary ===\n";
      std::cout << std::fixed << std::setprecision(2);
      std::cout << "  Algorithm        : " << sim.algorithm_name << '\n';
      std::cout << "  Status           : " << to_string(sim.status) << '\n';
      std::cout << "  Replan Events    : " << sim.replan_events.size() << '\n';
      for (const auto& evt : sim.replan_events) {
        std::cout << "    - Pop-Up " << evt.threat_id << " @ " << evt.uav_position << " (step "
                  << evt.step_index << ") -> replan " << evt.replan_runtime_us << " us ("
                  << evt.replan_nodes_expanded << " nodes)\n";
      }
      if (sim.succeeded()) {
        std::cout << "  Executed Dist    : " << sim.telemetry.smoothed_distance_km << " km | ETE "
                  << sim.telemetry.format_ete() << " | Fuel rem " << std::setprecision(1)
                  << sim.telemetry.fuel_remaining_pct << "%\n";
        std::cout << "  Survivability    : " << sim.baseline_survive_without_replan_pct
                  << "% (blind) -> " << sim.telemetry.survival_probability_pct
                  << "% (replanned)\n";
        std::cout << "  Total Compute    : " << sim.total_compute_us << " us ("
                  << sim.total_nodes_expanded << " nodes)\n";
      }

      if (!opts.export_sim_svg.empty()) {
        const int cell_px = (sim.final_map.width() > 90) ? 8 : 18;
        if (!SvgExporter::write_simulation_to_file(opts.export_sim_svg, sim, scenario.name,
                                                   cell_px, scenario.flight_profile)) {
          throw std::runtime_error("Failed to write simulation SVG to: " + opts.export_sim_svg);
        }
        std::cout << "Exported Simulation SVG -> " << opts.export_sim_svg << '\n';
      }

      if (!opts.export_json.empty()) {
        MissionResult as_mission;
        as_mission.status = sim.status;
        as_mission.algorithm_name = sim.algorithm_name;
        as_mission.requested_waypoints = sim.requested_waypoints;
        as_mission.stitched_path = sim.flown_path;
        as_mission.smoothed_path = sim.smoothed_flown_path;
        as_mission.geometric_distance = sim.total_grid_distance;
        as_mission.smoothed_distance = PathSmoother::polyline_length(sim.smoothed_flown_path);
        as_mission.cumulative_risk = sim.cumulative_risk;
        as_mission.max_cell_risk = sim.max_cell_risk;
        as_mission.total_metrics.nodes_expanded = sim.total_nodes_expanded;
        as_mission.total_metrics.runtime_us = sim.total_compute_us;
        if (!JsonExporter::write_to_file(opts.export_json, scenario.name, as_mission,
                                         effective_risk, opts.movement, &sim.telemetry)) {
          throw std::runtime_error("Failed to write JSON report to: " + opts.export_json);
        }
        std::cout << "Exported JSON report -> " << opts.export_json << '\n';
      }
      return sim.succeeded() ? 0 : 2;
    }

    const MissionResult mission = MissionPlanner::plan_mission(
        scenario.map, scenario.waypoints, *planner, cfg, opts.smooth);

    if (scenario.map.width() <= 80 && scenario.map.height() <= 45) {
      std::vector<GridPos> explored;
      if (opts.show_explored) {
        for (const auto& leg : mission.legs) {
          explored.insert(explored.end(), leg.explored_nodes.begin(), leg.explored_nodes.end());
        }
      }
      TerminalRenderOptions render_opts;
      render_opts.use_color = opts.use_color;
      render_opts.show_explored = opts.show_explored;
      std::cout << '\n'
                << TerminalVisualizer::render_map(scenario.map, mission.stitched_path,
                                                  scenario.waypoints, explored, render_opts);
    } else {
      std::cout << "\n[Terminal ASCII map skipped for large grid " << scenario.map.width() << 'x'
                << scenario.map.height() << "; use --export-svg to visualize.]\n";
    }

    std::cout << '\n'
              << TerminalVisualizer::render_mission_summary(mission, effective_risk, opts.movement);

    const FlightTelemetry telemetry = FlightTelemetry::compute(
        scenario.map, mission.stitched_path, mission.geometric_distance, mission.smoothed_distance,
        mission.cumulative_risk, scenario.flight_profile);
    if (mission.found()) {
      std::cout << std::fixed << std::setprecision(2)
                << "  Flight Telemetry : " << telemetry.smoothed_distance_km << " km | ETE "
                << telemetry.format_ete() << " | P(survive) " << std::setprecision(1)
                << telemetry.survival_probability_pct << "% | Exposed "
                << telemetry.exposed_path_pct << "%\n";
    }

    if (opts.compare && scenario.waypoints.size() >= 2) {
      const auto comparison = MissionPlanner::compare_algorithms(
          scenario.map, scenario.waypoints.front(), scenario.waypoints.back(), cfg);
      std::cout << TerminalVisualizer::render_comparison_table(comparison);
    }

    if (!opts.risk_sweep.empty() && scenario.waypoints.size() >= 2) {
      const auto sweep = MissionPlanner::sweep_risk_weights(
          scenario.map, scenario.waypoints.front(), scenario.waypoints.back(), *planner,
          opts.risk_sweep, cfg);
      std::cout << TerminalVisualizer::render_risk_sweep_table(sweep);
    }

    if (!opts.export_svg.empty()) {
      SvgExportOptions svg_opts;
      svg_opts.title = scenario.name;
      svg_opts.show_explored = opts.show_explored;
      svg_opts.cell_px = (scenario.map.width() > 90) ? 8 : 18;
      svg_opts.flight_profile = scenario.flight_profile;
      if (!SvgExporter::write_to_file(opts.export_svg, scenario.map, mission, svg_opts)) {
        throw std::runtime_error("Failed to write SVG to: " + opts.export_svg);
      }
      std::cout << "Exported SVG map -> " << opts.export_svg << '\n';
    }

    if (!opts.export_compare_svg.empty() && scenario.waypoints.size() >= 2) {
      PlanConfig cmp_cfg = cfg;
      cmp_cfg.record_explored = true;
      cmp_cfg.heuristic_weight = 1.0;

      const DijkstraPlanner dijkstra;
      const AStarPlanner astar;
      const PlanResult d_res =
          dijkstra.plan(scenario.map, scenario.waypoints.front(), scenario.waypoints.back(), cmp_cfg);
      const PlanResult a_res =
          astar.plan(scenario.map, scenario.waypoints.front(), scenario.waypoints.back(), cmp_cfg);

      const int cell_px = (scenario.map.width() > 90) ? 8 : 14;
      if (!SvgExporter::write_comparison_to_file(
              opts.export_compare_svg, scenario.map, d_res, a_res, scenario.waypoints.front(),
              scenario.waypoints.back(), scenario.name + " — Dijkstra vs A* Search Pruning",
              cell_px, scenario.flight_profile)) {
        throw std::runtime_error("Failed to write comparison SVG to: " + opts.export_compare_svg);
      }
      std::cout << "Exported Comparison SVG -> " << opts.export_compare_svg << '\n';
    }

    if (!opts.export_pareto_svg.empty() && scenario.waypoints.size() >= 2) {
      const AStarPlanner astar;
      const std::vector<double> weights =
          opts.risk_sweep.size() >= 3 ? opts.risk_sweep : std::vector<double>{0.0, 2.0, 10.0};
      const std::vector<std::string> labels{"Aggressive / Direct", "Balanced Mission",
                                            "Stealth / Low-Observable"};
      const std::vector<std::string> colors{"#ef4444", "#f59e0b", "#10b981"};
      const std::vector<bool> dashed{true, false, false};

      std::vector<ParetoOverlayItem> overlays;
      const std::size_t count = std::min<std::size_t>(weights.size(), 3U);
      for (std::size_t idx = 0; idx < count; ++idx) {
        PlanConfig pcfg = cfg;
        pcfg.risk_weight = weights[idx];
        pcfg.heuristic_weight = 1.0;
        PlanResult res =
            astar.plan(scenario.map, scenario.waypoints.front(), scenario.waypoints.back(), pcfg);
        std::vector<GridPos> smoothed =
            res.found() ? PathSmoother::smooth_line_of_sight(scenario.map, res.path)
                        : std::vector<GridPos>{};
        overlays.push_back(ParetoOverlayItem{labels[idx], weights[idx], colors[idx], dashed[idx],
                                             std::move(res), std::move(smoothed)});
      }

      const int cell_px = (scenario.map.width() > 90) ? 8 : 18;
      if (!SvgExporter::write_pareto_to_file(
              opts.export_pareto_svg, scenario.map, overlays, scenario.waypoints.front(),
              scenario.waypoints.back(), scenario.name + " — Tactical Risk Profile Comparison",
              cell_px, scenario.flight_profile)) {
        throw std::runtime_error("Failed to write Pareto SVG to: " + opts.export_pareto_svg);
      }
      std::cout << "Exported Pareto SVG -> " << opts.export_pareto_svg << '\n';
    }

    if (!opts.export_json.empty()) {
      if (!JsonExporter::write_to_file(opts.export_json, scenario.name, mission, effective_risk,
                                       opts.movement, &telemetry)) {
        throw std::runtime_error("Failed to write JSON report to: " + opts.export_json);
      }
      std::cout << "Exported JSON report -> " << opts.export_json << '\n';
    }

    return mission.found() ? 0 : 2;
  } catch (const std::exception& ex) {
    std::cerr << "Error: " << ex.what() << "\nRun with --help for usage.\n";
    return 1;
  }
}
