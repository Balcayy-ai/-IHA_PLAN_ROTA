#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

#include "uav_planner/core/cost_model.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"
#include "uav_planner/core/threat_source.hpp"

namespace uav_planner {
namespace {

TEST(GridPosTest, HashAndEqualityHandleNegativeAndBoundaryCoordinates) {
  // Given distinct grid positions including zero, positive, and negative boundaries
  const GridPos a{0, 0};
  const GridPos b{0, 1};
  const GridPos c{1, 0};
  const GridPos d{-1, -1};
  const GridPos e{1024, 2048};

  // When inserted into an unordered_set using GridPosHash
  std::unordered_set<GridPos, GridPosHash> visited{a, b, c, d, e, a};

  // Then all unique coordinates are preserved with distinct hashes
  EXPECT_EQ(visited.size(), 5U);
  EXPECT_TRUE(visited.contains(d));
  EXPECT_NE(GridPosHash{}(b), GridPosHash{}(c));
}

TEST(GridMapTest, RejectsNonPositiveDimensionsAndAcceptsMinimum1x1) {
  // Given invalid dimensions (0 and negative)
  EXPECT_THROW((void)GridMap(0, 5), std::invalid_argument);
  EXPECT_THROW((void)GridMap(5, 0), std::invalid_argument);
  EXPECT_THROW((void)GridMap(-3, 4), std::invalid_argument);

  // When creating the smallest valid 1x1 map
  const GridMap unit_map(1, 1);

  // Then only (0, 0) is in bounds and passable with zero neighbors
  EXPECT_EQ(unit_map.width(), 1);
  EXPECT_EQ(unit_map.height(), 1);
  EXPECT_EQ(unit_map.cell_count(), 1U);
  EXPECT_TRUE(unit_map.is_in_bounds({0, 0}));
  EXPECT_FALSE(unit_map.is_in_bounds({1, 0}));
  EXPECT_FALSE(unit_map.is_in_bounds({-1, 0}));
  EXPECT_TRUE(unit_map.is_passable({0, 0}));
  EXPECT_TRUE(unit_map.neighbors({0, 0}, MovementModel::EightWay).empty());
}

TEST(GridMapTest, PreventsDiagonalCornerCuttingBetweenNoFlyCells) {
  // Given a 3x3 map with two diagonally adjacent No-Fly cells blocking the NE corridor
  GridMap map(3, 3);
  map.set_no_fly({1, 0});
  map.set_no_fly({0, 1});

  // When querying 8-way neighbors from (0, 0) with corner-cutting prevention enabled
  const auto safe_neighbors = map.neighbors({0, 0}, MovementModel::EightWay, true);
  // Then (1, 1) must NOT be reachable diagonally
  EXPECT_TRUE(safe_neighbors.empty());

  // When corner-cutting prevention is explicitly disabled
  const auto unsafe_neighbors = map.neighbors({0, 0}, MovementModel::EightWay, false);
  // Then (1, 1) becomes reachable with distance sqrt(2)
  ASSERT_EQ(unsafe_neighbors.size(), 1U);
  EXPECT_EQ(unsafe_neighbors[0].pos, (GridPos{1, 1}));
  EXPECT_NEAR(unsafe_neighbors[0].step_distance, std::sqrt(2.0), 1e-9);
}

TEST(GridMapTest, FourWayAndEightWayNeighborCountsMatchCenterCell) {
  // Given an unobstructed 3x3 map
  const GridMap map(3, 3);

  // When querying neighbors of the center cell (1, 1)
  const auto four_way = map.neighbors({1, 1}, MovementModel::FourWay);
  const auto eight_way = map.neighbors({1, 1}, MovementModel::EightWay);

  // Then 4 cardinal and 8 full neighbors are returned
  EXPECT_EQ(four_way.size(), 4U);
  EXPECT_EQ(eight_way.size(), 8U);
}

TEST(GridMapTest, InflateObstaclesAddsSafetyBufferWithoutCascading) {
  // Given a 7x7 map with a single NoFlyZone cell at (3, 3)
  GridMap map(7, 7);
  map.set_no_fly({3, 3});

  // When inflating obstacles by clearance = 1 cell
  map.inflate_obstacles(1);

  // Then cardinal neighbors become SafetyBuffer (impassable) while distance-2 cells stay Free
  EXPECT_EQ(map.at({3, 3}).type, CellType::NoFlyZone);
  EXPECT_EQ(map.at({3, 2}).type, CellType::SafetyBuffer);
  EXPECT_EQ(map.at({4, 3}).type, CellType::SafetyBuffer);
  EXPECT_FALSE(map.is_passable({3, 2}));
  EXPECT_EQ(map.at({4, 4}).type, CellType::Free);  // distance sqrt(2) > 1
  EXPECT_EQ(map.at({3, 1}).type, CellType::Free);  // distance 2 > 1
  EXPECT_TRUE(map.is_passable({3, 1}));
}

TEST(ThreatSourceTest, FalloffModelsAreMonotonicBoundedAndSuperpose) {
  // Given three threat sources covering Gaussian, Linear, and InverseSquare falloffs
  const ThreatSource gaussian{"R-G", {10, 10}, 5.0, 4.0, ThreatFalloff::Gaussian};
  const ThreatSource linear{"R-L", {10, 10}, 5.0, 4.0, ThreatFalloff::Linear};
  const ThreatSource inv_sq{"R-I", {10, 10}, 5.0, 4.0, ThreatFalloff::InverseSquare};
  const ThreatSource zero_radius{"R-0", {10, 10}, 0.0, 4.0, ThreatFalloff::Gaussian};

  // Then at center, intensity equals peak; strictly decreases with distance; 0 outside radius
  for (const auto& src : {gaussian, linear, inv_sq}) {
    const double at_center = src.evaluate_at({10, 10});
    const double at_mid = src.evaluate_at({12, 10});
    const double at_edge = src.evaluate_at({15, 10});
    const double outside = src.evaluate_at({16, 10});

    EXPECT_NEAR(at_center, 4.0, 1e-9);
    EXPECT_GT(at_center, at_mid);
    EXPECT_GE(at_mid, at_edge);
    EXPECT_GE(at_edge, 0.0);
    EXPECT_DOUBLE_EQ(outside, 0.0);
  }
  EXPECT_DOUBLE_EQ(zero_radius.evaluate_at({10, 10}), 0.0);

  // When two threats overlap on a GridMap
  GridMap map(20, 20);
  map.add_threat(gaussian);
  map.add_threat(linear);

  // Then their intensities superpose additively
  EXPECT_NEAR(map.threat_at({10, 10}), 8.0, 1e-9);
  EXPECT_NEAR(map.max_threat(), 8.0, 1e-9);
}

TEST(CostModelTest, EnforcesAdmissibilityInvariantsAndComputesCompositeCost) {
  // Given invalid negative or NaN risk weights
  EXPECT_THROW((void)CostModel(-0.1), std::invalid_argument);
  EXPECT_THROW((void)CostModel(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);

  // Given a map with a radar threat and elevated terrain cell
  GridMap map(10, 10);
  EXPECT_THROW(map.set_base_cost({2, 2}, 0.5), std::invalid_argument);
  map.set_base_cost({2, 2}, 1.5);
  map.add_threat(ThreatSource{"SAM-1", {2, 2}, 4.0, 3.0, ThreatFalloff::Linear});

  // When computing step cost with risk_weight = 2.0 along a diagonal step
  const CostModel model(2.0);
  const double diag = std::sqrt(2.0);
  const double cost = model.step_cost(map, {1, 1}, {2, 2}, diag);

  // Then cost equals sqrt(2) * (1.5 + 2.0 * 3.0) and min_unit_cost remains >= 1.0
  EXPECT_NEAR(cost, diag * (1.5 + 2.0 * 3.0), 1e-9);
  EXPECT_GE(model.min_unit_cost(map), 1.0);
}

TEST(GridMapTest, ElevationRidgesCreateCeilingNfzAndCastTerrainMaskedRadarShadows) {
  // Given a 24x16 tactical map with a mountain ridge exceeding the 2000 m ceiling
  GridMap map(24, 16);
  map.add_elevation_ridge({12, 4}, {12, 12}, 2.0, 2500.0, 0.25, 2000.0);

  // Then ridge spine cells become impassable NoFlyZone and base_cost stays >= 1.0
  EXPECT_GT(map.max_elevation(), 2000.0);
  EXPECT_EQ(map.at({12, 8}).type, CellType::NoFlyZone);
  EXPECT_GE(map.min_base_cost(), 1.0);
  EXPECT_GT(map.base_cost_at({10, 8}), 1.0);

  // When placing a terrain-masked radar on the west side of the ridge
  map.add_threat(ThreatSource{"SAM-LOS", {8, 8}, 10.0, 5.0, ThreatFalloff::Gaussian, true});

  // Then cells on the illuminated west side receive threat, while cells directly behind the ridge
  // sit in a genuine radar shadow (0.0 threat despite being within nominal radius)
  EXPECT_GT(map.threat_at({9, 8}), 2.0);
  EXPECT_DOUBLE_EQ(map.threat_at({16, 8}), 0.0);
  EXPECT_FALSE(map.has_radar_line_of_sight({8, 8}, {16, 8}));
  EXPECT_TRUE(map.has_radar_line_of_sight({8, 8}, {9, 8}));
}

}  // namespace
}  // namespace uav_planner
