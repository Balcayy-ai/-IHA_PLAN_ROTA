#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "uav_planner/algorithms/astar_planner.hpp"
#include "uav_planner/algorithms/dijkstra_planner.hpp"
#include "uav_planner/core/grid_map.hpp"

namespace uav_planner {
namespace {

GridMap make_tactical_test_map() {
  GridMap map(30, 20);
  // Central no-fly mountain ridge with two flanking passes
  map.add_no_fly_rect(12, 4, 14, 15);
  map.add_no_fly_circle({21, 13}, 2.2);

  // Overlapping radar and SAM threats
  map.add_threat(ThreatSource{"RADAR-N", {13, 2}, 6.0, 5.0, ThreatFalloff::Gaussian});
  map.add_threat(ThreatSource{"SAM-S", {16, 17}, 6.5, 4.0, ThreatFalloff::InverseSquare});
  map.add_threat(ThreatSource{"EW-MID", {8, 10}, 5.0, 2.5, ThreatFalloff::Linear});
  return map;
}

void verify_valid_contiguous_path(const GridMap& map,
                                  const PlanResult& result,
                                  GridPos start,
                                  GridPos goal,
                                  MovementModel model) {
  ASSERT_TRUE(result.found());
  ASSERT_FALSE(result.path.empty());
  EXPECT_EQ(result.path.front(), start);
  EXPECT_EQ(result.path.back(), goal);

  for (std::size_t i = 0; i < result.path.size(); ++i) {
    EXPECT_TRUE(map.is_passable(result.path[i])) << "Impassable cell at step " << i;
    if (i > 0) {
      const int dx = std::abs(result.path[i].x - result.path[i - 1].x);
      const int dy = std::abs(result.path[i].y - result.path[i - 1].y);
      if (model == MovementModel::FourWay) {
        EXPECT_EQ(dx + dy, 1);
      } else {
        EXPECT_LE(dx, 1);
        EXPECT_LE(dy, 1);
        EXPECT_GT(dx + dy, 0);
      }
    }
  }
}

TEST(PlannersTest, AStarMatchesDijkstraOptimalCostAndExpandsFewerNodes) {
  // Given a tactical map with NFZs and multiple overlapping threats
  const GridMap map = make_tactical_test_map();
  const GridPos start{1, 10};
  const GridPos goal{28, 10};

  PlanConfig cfg;
  cfg.movement = MovementModel::EightWay;
  cfg.risk_weight = 3.0;
  cfg.record_explored = true;

  const DijkstraPlanner dijkstra;
  const AStarPlanner astar;

  // When planning with Dijkstra, A* (Octile), and A* (Euclidean)
  const PlanResult d_res = dijkstra.plan(map, start, goal, cfg);

  cfg.heuristic = HeuristicType::Octile;
  const PlanResult a_oct = astar.plan(map, start, goal, cfg);

  cfg.heuristic = HeuristicType::Euclidean;
  const PlanResult a_euc = astar.plan(map, start, goal, cfg);

  // Then all three find valid paths with identical optimal cost, and A* expands fewer nodes
  verify_valid_contiguous_path(map, d_res, start, goal, MovementModel::EightWay);
  verify_valid_contiguous_path(map, a_oct, start, goal, MovementModel::EightWay);
  verify_valid_contiguous_path(map, a_euc, start, goal, MovementModel::EightWay);

  EXPECT_NEAR(a_oct.total_cost, d_res.total_cost, 1e-6);
  EXPECT_NEAR(a_euc.total_cost, d_res.total_cost, 1e-6);
  EXPECT_LT(a_oct.metrics.nodes_expanded, d_res.metrics.nodes_expanded);
  EXPECT_LE(a_oct.metrics.nodes_expanded, a_euc.metrics.nodes_expanded);
  EXPECT_EQ(a_oct.explored_nodes.size(), a_oct.metrics.nodes_expanded);
}

TEST(PlannersTest, FourWayManhattanAStarMatchesDijkstraOptimality) {
  // Given a tactical map using 4-way movement
  const GridMap map = make_tactical_test_map();
  const GridPos start{2, 2};
  const GridPos goal{27, 17};

  PlanConfig cfg;
  cfg.movement = MovementModel::FourWay;
  cfg.heuristic = HeuristicType::Manhattan;
  cfg.risk_weight = 2.0;

  const DijkstraPlanner dijkstra;
  const AStarPlanner astar;

  // When planning with both algorithms
  const PlanResult d_res = dijkstra.plan(map, start, goal, cfg);
  const PlanResult a_res = astar.plan(map, start, goal, cfg);

  // Then optimal costs match exactly
  verify_valid_contiguous_path(map, a_res, start, goal, MovementModel::FourWay);
  EXPECT_NEAR(a_res.total_cost, d_res.total_cost, 1e-6);
  EXPECT_LE(a_res.metrics.nodes_expanded, d_res.metrics.nodes_expanded);
}

TEST(PlannersTest, HigherRiskWeightDetoursAroundRadarZone) {
  // Given an open 25x15 map with a strong radar placed directly on the straight line
  GridMap map(25, 15);
  map.add_threat(ThreatSource{"SAM-CENTER", {12, 7}, 5.5, 6.0, ThreatFalloff::Gaussian});

  const GridPos start{1, 7};
  const GridPos goal{23, 7};
  const AStarPlanner astar;

  // When planning with aggressive (risk_weight = 0) vs stealth (risk_weight = 12) profiles
  PlanConfig fast_cfg;
  fast_cfg.risk_weight = 0.0;
  const PlanResult fast_res = astar.plan(map, start, goal, fast_cfg);

  PlanConfig stealth_cfg;
  stealth_cfg.risk_weight = 12.0;
  const PlanResult stealth_res = astar.plan(map, start, goal, stealth_cfg);

  // Then stealth route travels farther geometrically to dramatically reduce radar exposure
  ASSERT_TRUE(fast_res.found());
  ASSERT_TRUE(stealth_res.found());
  EXPECT_LT(fast_res.geometric_distance, stealth_res.geometric_distance);
  EXPECT_LT(stealth_res.cumulative_risk, fast_res.cumulative_risk * 0.25);
  EXPECT_LT(stealth_res.max_cell_risk, fast_res.max_cell_risk);
}

TEST(PlannersTest, WeightedAStarRespectsBoundedSuboptimality) {
  // Given a tactical map and suboptimality bound w = 2.0
  const GridMap map = make_tactical_test_map();
  const GridPos start{1, 10};
  const GridPos goal{28, 10};
  const AStarPlanner astar;

  PlanConfig opt_cfg;
  opt_cfg.risk_weight = 2.0;
  opt_cfg.heuristic_weight = 1.0;

  PlanConfig weighted_cfg = opt_cfg;
  weighted_cfg.heuristic_weight = 2.0;

  // When comparing optimal A* vs Weighted A*
  const PlanResult opt_res = astar.plan(map, start, goal, opt_cfg);
  const PlanResult w_res = astar.plan(map, start, goal, weighted_cfg);

  // Then Weighted A* cost stays within w * C*
  ASSERT_TRUE(opt_res.found());
  ASSERT_TRUE(w_res.found());
  EXPECT_LE(w_res.total_cost, opt_res.total_cost * 2.0 + 1e-6);
  EXPECT_GE(w_res.total_cost + 1e-6, opt_res.total_cost);
}

TEST(PlannersTest, HandlesStartEqualsGoalAndBoundary1x1Map) {
  // Given a minimal 1x1 map where start == goal
  const GridMap unit_map(1, 1);
  const AStarPlanner astar;
  const DijkstraPlanner dijkstra;

  // When planning from (0, 0) to (0, 0)
  const PlanResult a_res = astar.plan(unit_map, {0, 0}, {0, 0});
  const PlanResult d_res = dijkstra.plan(unit_map, {0, 0}, {0, 0});

  // Then both return Found with cost 0 and single-point path
  for (const auto& res : {a_res, d_res}) {
    ASSERT_TRUE(res.found());
    ASSERT_EQ(res.path.size(), 1U);
    EXPECT_EQ(res.path[0], (GridPos{0, 0}));
    EXPECT_DOUBLE_EQ(res.total_cost, 0.0);
    EXPECT_DOUBLE_EQ(res.geometric_distance, 0.0);
  }
}

TEST(PlannersTest, ReturnsUnreachableWhenWallDividesMap) {
  // Given a 10x10 map completely split by a vertical NFZ wall
  GridMap map(10, 10);
  map.add_no_fly_rect(5, 0, 5, 9);

  const AStarPlanner astar;
  const DijkstraPlanner dijkstra;

  // When planning across the sealed barrier
  const PlanResult a_res = astar.plan(map, {1, 5}, {8, 5});
  const PlanResult d_res = dijkstra.plan(map, {1, 5}, {8, 5});

  // Then both cleanly report Unreachable
  EXPECT_EQ(a_res.status, PlanStatus::Unreachable);
  EXPECT_EQ(d_res.status, PlanStatus::Unreachable);
  EXPECT_TRUE(a_res.path.empty());
  EXPECT_TRUE(d_res.path.empty());
}

TEST(PlannersTest, ValidatesStartGoalAndConfigurationErrors) {
  GridMap map(6, 6);
  map.set_no_fly({0, 0});
  map.set_no_fly({5, 5});
  const AStarPlanner astar;

  // Invalid start (NFZ / out of bounds)
  EXPECT_EQ(astar.plan(map, {0, 0}, {3, 3}).status, PlanStatus::InvalidStart);
  EXPECT_EQ(astar.plan(map, {-1, 2}, {3, 3}).status, PlanStatus::InvalidStart);

  // Invalid goal (NFZ / out of bounds)
  EXPECT_EQ(astar.plan(map, {1, 1}, {5, 5}).status, PlanStatus::InvalidGoal);
  EXPECT_EQ(astar.plan(map, {1, 1}, {6, 1}).status, PlanStatus::InvalidGoal);

  // Invalid config (negative risk weight or heuristic weight < 1.0)
  PlanConfig bad_risk;
  bad_risk.risk_weight = -1.0;
  EXPECT_EQ(astar.plan(map, {1, 1}, {4, 4}, bad_risk).status, PlanStatus::InvalidConfig);

  PlanConfig bad_weight;
  bad_weight.heuristic_weight = 0.5;
  EXPECT_EQ(astar.plan(map, {1, 1}, {4, 4}, bad_weight).status, PlanStatus::InvalidConfig);

  PlanConfig nan_weight;
  nan_weight.heuristic_weight = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(astar.plan(map, {1, 1}, {4, 4}, nan_weight).status, PlanStatus::InvalidConfig);
}

TEST(PlannersTest, DoesNotSqueezeDiagonallyThroughCheckerboardBarrier) {
  // Given a diagonal checkerboard barrier blocking (0,0)->(3,3) unless corner-cutting is allowed
  GridMap map(4, 4);
  map.set_no_fly({0, 2});
  map.set_no_fly({1, 1});
  map.set_no_fly({2, 0});
  map.set_no_fly({0, 3});
  map.set_no_fly({3, 0});

  const AStarPlanner astar;
  PlanConfig cfg;
  cfg.movement = MovementModel::EightWay;
  cfg.prevent_corner_cutting = true;

  // When corner-cutting is forbidden
  const PlanResult blocked = astar.plan(map, {0, 0}, {3, 3}, cfg);
  EXPECT_EQ(blocked.status, PlanStatus::Unreachable);

  // When corner-cutting is explicitly allowed
  cfg.prevent_corner_cutting = false;
  const PlanResult allowed = astar.plan(map, {0, 0}, {3, 3}, cfg);
  EXPECT_TRUE(allowed.found());
}

}  // namespace
}  // namespace uav_planner
