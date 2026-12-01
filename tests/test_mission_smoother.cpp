#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/path_smoother.hpp"
#include "uav_planner/core/grid_map.hpp"

namespace uav_planner {
namespace {

TEST(PathSmootherTest, SupercoverLineOfSightRejectsCornerClippingAndHighThreat) {
  // Given a 6x6 map with an NFZ blocking a diagonal corner and a radar in the middle
  GridMap map(6, 6);
  map.set_no_fly({2, 1});
  map.set_no_fly({1, 2});

  // When checking LOS from (0, 0) to (3, 3) across the diagonal gap
  EXPECT_FALSE(PathSmoother::has_safe_line_of_sight(map, {0, 0}, {3, 3}, 10.0));

  // Given a clear map with a localized radar at (2, 2)
  GridMap radar_map(6, 6);
  radar_map.add_threat(ThreatSource{"R1", {2, 2}, 1.5, 5.0, ThreatFalloff::Linear});

  // Then LOS through (2, 2) is rejected when max_allowed_threat is 0.0, accepted at 5.0
  EXPECT_FALSE(PathSmoother::has_safe_line_of_sight(radar_map, {0, 2}, {4, 2}, 0.0));
  EXPECT_TRUE(PathSmoother::has_safe_line_of_sight(radar_map, {0, 2}, {4, 2}, 5.0));
}

TEST(PathSmootherTest, ReducesStaircaseWaypointsWithoutEnteringThreatCore) {
  // Given a 20x12 map with a radar blocking the direct line
  GridMap map(20, 12);
  map.add_threat(ThreatSource{"SAM", {10, 6}, 4.5, 8.0, ThreatFalloff::Gaussian});

  const AStarPlanner astar;
  PlanConfig cfg;
  cfg.risk_weight = 15.0;
  const PlanResult res = astar.plan(map, {1, 6}, {18, 6}, cfg);
  ASSERT_TRUE(res.found());

  // When applying threat-aware LOS smoothing
  const auto smoothed = PathSmoother::smooth_line_of_sight(map, res.path);

  // Then smoothed waypoint count and geometric length do not exceed the grid path,
  // and every smoothed segment obeys safe LOS under the path's peak threat.
  ASSERT_GE(smoothed.size(), 2U);
  EXPECT_EQ(smoothed.front(), res.path.front());
  EXPECT_EQ(smoothed.back(), res.path.back());
  EXPECT_LT(smoothed.size(), res.path.size());
  EXPECT_LE(PathSmoother::polyline_length(smoothed), res.geometric_distance + 1e-6);

  for (std::size_t i = 1; i < smoothed.size(); ++i) {
    EXPECT_TRUE(PathSmoother::has_safe_line_of_sight(
        map, smoothed[i - 1], smoothed[i], res.max_cell_risk * 1.05 + 1e-6));
  }
}

TEST(MissionPlannerTest, PlansMultiWaypointMissionAndPreservesAllWaypoints) {
  // Given a 20x20 map and 4 mandatory ISR mission waypoints
  GridMap map(20, 20);
  map.add_no_fly_rect(9, 4, 10, 14);
  map.add_threat(ThreatSource{"R1", {5, 10}, 4.0, 3.0, ThreatFalloff::Gaussian});

  const std::vector<GridPos> waypoints{{1, 1}, {1, 18}, {18, 18}, {18, 1}};
  const AStarPlanner astar;
  PlanConfig cfg;
  cfg.risk_weight = 3.0;

  // When planning the full multi-leg mission with smoothing enabled
  const MissionResult mission = MissionPlanner::plan_mission(map, waypoints, astar, cfg, true);

  // Then all 3 legs succeed, stitched path visits every waypoint without duplicate joints
  ASSERT_TRUE(mission.found());
  EXPECT_EQ(mission.legs.size(), 3U);
  EXPECT_EQ(mission.stitched_path.front(), waypoints.front());
  EXPECT_EQ(mission.stitched_path.back(), waypoints.back());
  EXPECT_EQ(mission.smoothed_path.front(), waypoints.front());
  EXPECT_EQ(mission.smoothed_path.back(), waypoints.back());
  EXPECT_LE(mission.smoothed_distance, mission.geometric_distance + 1e-6);

  for (std::size_t i = 1; i < mission.stitched_path.size(); ++i) {
    EXPECT_NE(mission.stitched_path[i], mission.stitched_path[i - 1]);
  }
}

TEST(MissionPlannerTest, FailsCleanlyWhenAnyIntermediateWaypointIsUnreachable) {
  // Given a map split by a vertical wall and a waypoint behind the wall
  GridMap map(12, 10);
  map.add_no_fly_rect(6, 0, 6, 9);

  const AStarPlanner astar;
  const MissionResult bad_mission =
      MissionPlanner::plan_mission(map, {{1, 1}, {2, 8}, {10, 5}}, astar);
  EXPECT_EQ(bad_mission.status, PlanStatus::Unreachable);
  EXPECT_TRUE(bad_mission.stitched_path.empty());

  // Given fewer than 2 waypoints
  const MissionResult single_wp = MissionPlanner::plan_mission(map, {{1, 1}}, astar);
  EXPECT_EQ(single_wp.status, PlanStatus::InvalidConfig);
}

TEST(MissionPlannerTest, CompareAlgorithmsAndRiskSweepProduceConsistentMetrics) {
  GridMap map(24, 16);
  map.add_no_fly_rect(10, 3, 11, 11);
  map.add_threat(ThreatSource{"R1", {11, 13}, 5.0, 5.0, ThreatFalloff::Gaussian});

  const auto comparison = MissionPlanner::compare_algorithms(map, {1, 8}, {22, 8});
  ASSERT_EQ(comparison.size(), 5U);
  // Dijkstra (0), A* Euclidean (1), A* Octile (2) must share exact optimal total cost
  EXPECT_NEAR(comparison[0].total_cost, comparison[1].total_cost, 1e-6);
  EXPECT_NEAR(comparison[0].total_cost, comparison[2].total_cost, 1e-6);

  const AStarPlanner astar;
  const auto sweep =
      MissionPlanner::sweep_risk_weights(map, {1, 8}, {22, 8}, astar, {0.0, 2.0, 10.0});
  ASSERT_EQ(sweep.size(), 3U);
  EXPECT_GE(sweep[0].second.cumulative_risk, sweep[2].second.cumulative_risk);
}

}  // namespace
}  // namespace uav_planner
