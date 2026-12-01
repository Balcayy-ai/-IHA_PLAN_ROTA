#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/core/cost_model.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/io/svg_exporter.hpp"
#include "uav_planner/sim/mission_simulator.hpp"

namespace uav_planner {
namespace {

TEST(SimulationTest, AnisotropicWindPreservesAdmissibilityAndAStarOptimality) {
  // Given a strong easterly headwind (-15 m/s) and crosswind (+6 m/s)
  FlightProfile profile;
  profile.cruise_speed_mps = 45.0;
  profile.wind = WindVector{-15.0, 6.0};

  // Then directional wind cost multiplier is strictly >= 1.0 in all headings,
  // and flying into headwind (+x) costs strictly more than flying with tailwind (-x)
  const double mult_head = profile.wind_cost_multiplier(1.0, 0.0);
  const double mult_tail = profile.wind_cost_multiplier(-1.0, 0.0);
  const double mult_cross = profile.wind_cost_multiplier(0.0, 1.0);
  EXPECT_GE(mult_head, 1.0);
  EXPECT_GE(mult_tail, 1.0);
  EXPECT_GE(mult_cross, 1.0);
  EXPECT_GT(mult_head, mult_tail);

  // When planning on a tactical map with strong directional wind
  GridMap map(24, 16);
  map.add_no_fly_rect(10, 4, 11, 10);
  map.add_threat(ThreatSource{"SAM-W", {13, 12}, 5.0, 4.0, ThreatFalloff::Gaussian});

  PlanConfig cfg;
  cfg.risk_weight = 3.0;
  cfg.flight_profile = profile;

  const DijkstraPlanner dijkstra;
  const AStarPlanner astar;
  const PlanResult d_res = dijkstra.plan(map, {2, 8}, {21, 8}, cfg);
  const PlanResult a_res = astar.plan(map, {2, 8}, {21, 8}, cfg);

  // Then A* (Octile) still achieves exact Dijkstra optimal cost under directional wind
  ASSERT_TRUE(d_res.found());
  ASSERT_TRUE(a_res.found());
  EXPECT_NEAR(a_res.total_cost, d_res.total_cost, 1e-6);
  EXPECT_LE(a_res.metrics.nodes_expanded, d_res.metrics.nodes_expanded);
}

TEST(SimulationTest, DynamicPopUpThreatTriggersCausalReplanAndBoostsSurvivability) {
  // Given a 36x20 open corridor with a hidden pop-up SAM directly on the straight path
  GridMap map(36, 20);
  const std::vector<GridPos> waypoints{{2, 10}, {33, 10}};
  const std::vector<PopupThreatEvent> popups{
      PopupThreatEvent{
          0.30,
          ThreatSource{"SA-15-TEST", {20, 10}, 7.0, 7.0, ThreatFalloff::Gaussian, false},
      },
  };

  PlanConfig cfg;
  cfg.risk_weight = 7.0;
  cfg.flight_profile.wind = WindVector{-8.0, 3.0};
  cfg.flight_profile.fuel_capacity_kg = 20.0;

  const AStarPlanner astar;

  // When simulating closed-loop flight with mid-flight pop-up detection
  const SimulationResult sim =
      DynamicMissionSimulator::simulate(map, waypoints, popups, astar, cfg);

  // Then replanning triggers once, avoids the ambush, boosts survivability,
  // preserves the causal alert position in smoothed_flown_path, and reports fuel usage
  ASSERT_TRUE(sim.succeeded());
  ASSERT_EQ(sim.replan_events.size(), 1U);
  EXPECT_TRUE(sim.replan_events[0].replan_succeeded);
  EXPECT_GT(sim.telemetry.survival_probability_pct, sim.baseline_survive_without_replan_pct + 20.0);
  EXPECT_GT(sim.telemetry.fuel_used_kg, 0.0);
  EXPECT_LT(sim.telemetry.fuel_remaining_pct, 100.0);

  const GridPos replan_pos = sim.replan_events[0].uav_position;
  const bool causal_preserved =
      std::find(sim.smoothed_flown_path.begin(), sim.smoothed_flown_path.end(), replan_pos) !=
      sim.smoothed_flown_path.end();
  EXPECT_TRUE(causal_preserved);
}

TEST(SimulationTest, SimulationSvgIncludesAlertMarkerWindAndTelemetry) {
  GridMap map(24, 14);
  const std::vector<PopupThreatEvent> popups{
      PopupThreatEvent{0.35, ThreatSource{"SA-15", {14, 7}, 5.0, 6.0, ThreatFalloff::Gaussian}},
  };
  PlanConfig cfg;
  cfg.risk_weight = 6.0;
  cfg.flight_profile.wind = WindVector{-10.0, 4.0};

  const AStarPlanner astar;
  const SimulationResult sim =
      DynamicMissionSimulator::simulate(map, {{2, 7}, {21, 7}}, popups, astar, cfg);
  ASSERT_TRUE(sim.succeeded());

  const std::string svg = SvgExporter::to_simulation_svg(sim, "Pop-Up Sim", 14, cfg.flight_profile);
  EXPECT_NE(svg.find("<svg "), std::string::npos);
  EXPECT_NE(svg.find("CLOSED-LOOP DYNAMIC POP-UP"), std::string::npos);
  EXPECT_NE(svg.find("POP-UP SA-15"), std::string::npos);
  EXPECT_NE(svg.find("WIND"), std::string::npos);
  EXPECT_NE(svg.find("FUEL REM"), std::string::npos);
}

}  // namespace
}  // namespace uav_planner
