#include <gtest/gtest.h>

#include <cmath>

#include "uav_planner/algorithms/heuristics.hpp"
#include "uav_planner/core/grid_map.hpp"

namespace uav_planner {
namespace {

TEST(HeuristicsTest, EvaluateExactValuesForAllHeuristicTypes) {
  // Given two coordinates separated by dx = 3, dy = 4
  const GridPos a{1, 2};
  const GridPos b{4, 6};

  // When evaluating all four heuristics with unit_cost = 1.0
  const double zero = evaluate_heuristic(HeuristicType::Zero, a, b, 1.0);
  const double manhattan = evaluate_heuristic(HeuristicType::Manhattan, a, b, 1.0);
  const double euclidean = evaluate_heuristic(HeuristicType::Euclidean, a, b, 1.0);
  const double octile = evaluate_heuristic(HeuristicType::Octile, a, b, 1.0);

  // Then exact geometric lower bounds hold and ordering Zero <= Euclidean <= Octile <= Manhattan
  EXPECT_DOUBLE_EQ(zero, 0.0);
  EXPECT_DOUBLE_EQ(manhattan, 7.0);
  EXPECT_NEAR(euclidean, 5.0, 1e-9);
  EXPECT_NEAR(octile, 1.0 + 3.0 * std::sqrt(2.0), 1e-9);
  EXPECT_LE(zero, euclidean);
  EXPECT_LE(euclidean, octile);
  EXPECT_LE(octile, manhattan);
}

TEST(HeuristicsTest, AdmissibilityCheckFlagsManhattanOnEightWayGrid) {
  // Given 4-way and 8-way movement models
  EXPECT_TRUE(is_admissible_for(HeuristicType::Zero, MovementModel::FourWay));
  EXPECT_TRUE(is_admissible_for(HeuristicType::Manhattan, MovementModel::FourWay));
  EXPECT_TRUE(is_admissible_for(HeuristicType::Euclidean, MovementModel::EightWay));
  EXPECT_TRUE(is_admissible_for(HeuristicType::Octile, MovementModel::EightWay));

  // Then Manhattan is NOT admissible on an 8-way grid because diagonal cost sqrt(2) < 2
  EXPECT_FALSE(is_admissible_for(HeuristicType::Manhattan, MovementModel::EightWay));
}

TEST(HeuristicsTest, ZeroDistanceAtIdenticalCoordinates) {
  const GridPos p{7, 9};
  for (const HeuristicType h : {HeuristicType::Zero, HeuristicType::Manhattan,
                                HeuristicType::Euclidean, HeuristicType::Octile}) {
    EXPECT_DOUBLE_EQ(evaluate_heuristic(h, p, p, 2.5), 0.0);
  }
}

}  // namespace
}  // namespace uav_planner
