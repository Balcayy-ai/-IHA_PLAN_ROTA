#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/io/json_exporter.hpp"
#include "uav_planner/io/scenario_loader.hpp"
#include "uav_planner/io/svg_exporter.hpp"
#include "uav_planner/io/terminal_visualizer.hpp"

namespace uav_planner {
namespace {

TEST(ScenarioIoTest, ParsesValidScenarioWithWaypointsNfzClearanceAndThreats) {
  // Given a complete scenario definition with terrain elevation, LOS masking, and flight profile
  constexpr std::string_view kScenario = R"(
    # Header comment
    name Unit Test Sector
    description Test airspace
    size 20 12
    cell_size_m 300
    cruise_speed_mps 50
    clearance 1
    risk_weight 4.5
    start 1 6
    waypoint 10 2
    goal 18 6
    elevation_ridge 8 5 9 9 2.0 2400 0.2 2000
    elevation_hill 14 8 3.0 1200 0.1 0
    threat SAM-1 6 7 6.0 5.0 gaussian masked
    threat EW-2 15 3 3.0 2.0 inverse_square
  )";

  // When loading the scenario
  const MissionScenario sc = ScenarioLoader::load_from_string(kScenario);

  // Then dimensions, flight profile, elevation, masked threats, and waypoints match
  EXPECT_EQ(sc.name, "Unit Test Sector");
  EXPECT_EQ(sc.map.width(), 20);
  EXPECT_EQ(sc.map.height(), 12);
  EXPECT_DOUBLE_EQ(sc.flight_profile.cell_size_m, 300.0);
  EXPECT_DOUBLE_EQ(sc.flight_profile.cruise_speed_mps, 50.0);
  ASSERT_EQ(sc.waypoints.size(), 3U);
  EXPECT_EQ(sc.waypoints[0], (GridPos{1, 6}));
  EXPECT_EQ(sc.waypoints[1], (GridPos{10, 2}));
  EXPECT_EQ(sc.waypoints[2], (GridPos{18, 6}));
  EXPECT_DOUBLE_EQ(sc.default_risk_weight, 4.5);
  EXPECT_EQ(sc.map.at({8, 6}).type, CellType::NoFlyZone);
  EXPECT_GT(sc.map.elevation_at({14, 8}), 1000.0);
  EXPECT_GT(sc.map.threat_at({6, 7}), 4.9);
  EXPECT_EQ(sc.map.threats().size(), 2U);
  EXPECT_TRUE(sc.map.threats()[0].terrain_masked);
  EXPECT_FALSE(sc.map.threats()[1].terrain_masked);
}

TEST(ScenarioIoTest, RejectsMalformedOrIncompleteScenarios) {
  // Missing required size / start / goal
  EXPECT_THROW((void)ScenarioLoader::load_from_string("start 0 0\ngoal 5 5\n"), std::runtime_error);
  EXPECT_THROW((void)ScenarioLoader::load_from_string("size 10 10\ngoal 5 5\n"), std::runtime_error);
  EXPECT_THROW((void)ScenarioLoader::load_from_string("size 10 10\nstart 0 0\n"),
               std::runtime_error);

  // Unknown directive or invalid falloff
  EXPECT_THROW((void)ScenarioLoader::load_from_string("size 10 10\nstart 0 0\ngoal 9 9\nbogus 1\n"),
               std::runtime_error);
  EXPECT_THROW((void)ScenarioLoader::load_from_string(
                   "size 10 10\nstart 0 0\ngoal 9 9\nthreat R1 5 5 3.0 2.0 invalid_mode\n"),
               std::runtime_error);
}

TEST(ScenarioIoTest, GeneratesWellFormedTerminalSvgAndJsonOutputs) {
  // Given a planned mission and Dijkstra vs A* comparison
  GridMap map(16, 10);
  map.add_no_fly_rect(7, 2, 8, 6);
  map.add_threat(ThreatSource{"SAM-A", {8, 8}, 4.0, 4.0, ThreatFalloff::Gaussian});

  const AStarPlanner astar;
  const DijkstraPlanner dijkstra;
  PlanConfig cfg;
  cfg.risk_weight = 3.0;
  cfg.record_explored = true;

  const MissionResult mission = MissionPlanner::plan_mission(map, {{1, 5}, {14, 5}}, astar, cfg, true);
  ASSERT_TRUE(mission.found());

  // When rendering terminal ASCII, SVG, comparison SVG, and JSON
  TerminalRenderOptions term_opts;
  term_opts.use_color = false;
  term_opts.show_explored = true;
  const std::string ascii = TerminalVisualizer::render_map(
      map, mission.stitched_path, mission.requested_waypoints, mission.legs[0].explored_nodes,
      term_opts);
  const FlightTelemetry tele = FlightTelemetry::compute(
      map, mission.stitched_path, mission.geometric_distance, mission.smoothed_distance,
      mission.cumulative_risk);
  const std::string svg = SvgExporter::to_svg(map, mission);
  const std::string cmp_svg = SvgExporter::to_comparison_svg(
      map, dijkstra.plan(map, {1, 5}, {14, 5}, cfg), mission.legs[0], {1, 5}, {14, 5}, "Compare");
  const std::string pareto_svg = SvgExporter::to_pareto_svg(
      map,
      {ParetoOverlayItem{"Stealth", 5.0, "#34d399", false, mission.legs[0], mission.smoothed_path}},
      {1, 5}, {14, 5}, "Pareto");
  const std::string json =
      JsonExporter::to_json("Unit \"Test\"", mission, cfg.risk_weight, cfg.movement, &tele);

  // Then all outputs contain expected structural markers and proper escaping
  EXPECT_NE(ascii.find('S'), std::string::npos);
  EXPECT_NE(ascii.find('G'), std::string::npos);
  EXPECT_NE(ascii.find('#'), std::string::npos);
  EXPECT_NE(svg.find("<svg "), std::string::npos);
  EXPECT_NE(svg.find("</svg>"), std::string::npos);
  EXPECT_NE(svg.find("SAM-A"), std::string::npos);
  EXPECT_NE(svg.find("P(SURVIVE)"), std::string::npos);
  EXPECT_NE(cmp_svg.find("Exact Optimal Cost Match"), std::string::npos);
  EXPECT_NE(pareto_svg.find("Multi-profile risk weight sweep"), std::string::npos);
  EXPECT_NE(json.find("\"Unit \\\"Test\\\"\""), std::string::npos);
  EXPECT_NE(json.find("\"status\": \"Found\""), std::string::npos);
  EXPECT_NE(json.find("\"survival_probability_pct\":"), std::string::npos);
  EXPECT_NE(json.find("\"nodes_expanded\":"), std::string::npos);
}

}  // namespace
}  // namespace uav_planner
