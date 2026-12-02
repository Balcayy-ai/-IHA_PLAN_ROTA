#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// Normalized 8-dimensional tactical environment feature vector extracted directly from
/// a GridMap + mission waypoints + FlightProfile in O(W*H) (< 0.05 ms).
struct TacticalFeatures {
  double threat_density{0.0};    ///< f0: Fraction of cells with threat > 0.05.
  double corridor_threat{0.0};   ///< f1: Mean threat sampled along straight waypoint corridors / 4.
  double peak_threat{0.0};       ///< f2: Normalized peak radar threat intensity (max / 10).
  double obstacle_density{0.0};  ///< f3: Fraction of NFZ + SafetyBuffer cells.
  double wind_ratio{0.0};        ///< f4: |wind| / cruise_speed_mps, clamped to [0, 1].
  double fuel_tightness{0.0};    ///< f5: Straight-line fuel burn / fuel_capacity_kg, in [0, 1].
  double popup_intensity{0.0};   ///< f6: Normalized dynamic pop-up threat count (min(1, n / 2)).
  double map_scale{0.0};         ///< f7: Normalized grid scale sqrt(W*H) / 150, in [0, 1].

  [[nodiscard]] std::array<double, 8> to_array() const noexcept {
    return {threat_density, corridor_threat, peak_threat,     obstacle_density,
            wind_ratio,     fuel_tightness,  popup_intensity, map_scale};
  }
};

/// Recommended planner hyperparameters predicted by the trained TacticalPolicyModel.
struct PolicyPrediction {
  double risk_weight{6.5};
  double heuristic_weight{1.0};
  std::string regime_label{"Balanced Tactical"};
  TacticalFeatures features{};
};

/// Learned linear + interaction basis policy model trained offline via Ridge Regression
/// over 150+ multi-regime tactical scenarios evaluated on the native C++20 solver.
///
/// Basis phi(x) (13 dimensions):
///   [1, f0, f1, f2, f3, f4, f5, f6, f7, f0*f1, f1*f6, f4*f5, f7*f7]
class TacticalPolicyModel {
 public:
  static constexpr std::size_t kBasisDim = 13U;

  // BEGIN_TRAINED_POLICY_WEIGHTS (auto-updated by scripts/train_tactical_policy.py)
  static constexpr int kTrainingScenarios = 150;
  static constexpr int kTrainingRollouts = 2250;
  static constexpr double kHeldOutMeanSurvivePct = 84.27;
  static constexpr double kHeldOutBaselineSurvivePct = 82.90;

  static constexpr std::array<double, kBasisDim> kRiskWeightBeta = {
      8.635095, -0.039708, -0.101079, -0.171405, 0.106571, -0.026002, 0.016371, 0.130063, 0.146478, -0.091174, 0.038699, -0.015584, 0.208545,
  };
  static constexpr std::array<double, kBasisDim> kHeuristicWeightBeta = {
      1.186815, -0.005334, 0.003362, 0.004778, 0.000182, 0.004970, 0.002233, 0.020699, 0.006904, -0.002958, 0.007179, 0.001286, 0.002803,
  };
  // END_TRAINED_POLICY_WEIGHTS

  [[nodiscard]] static TacticalFeatures extract_features(
      const GridMap& map,
      const std::vector<GridPos>& waypoints,
      const FlightProfile& profile,
      std::size_t popup_count = 0U) noexcept {
    TacticalFeatures f;
    const std::size_t total = std::max<std::size_t>(1U, map.cell_count());

    std::size_t threat_cells = 0U;
    std::size_t blocked_cells = 0U;
    for (int y = 0; y < map.height(); ++y) {
      for (int x = 0; x < map.width(); ++x) {
        const Cell& c = map.at({x, y});
        if (c.threat_intensity > 0.05) {
          ++threat_cells;
        }
        if (c.type != CellType::Free) {
          ++blocked_cells;
        }
      }
    }

    f.threat_density =
        std::clamp(static_cast<double>(threat_cells) / static_cast<double>(total), 0.0, 1.0);
    f.obstacle_density =
        std::clamp(static_cast<double>(blocked_cells) / static_cast<double>(total), 0.0, 1.0);
    f.peak_threat = std::clamp(map.max_threat() / 10.0, 0.0, 1.0);

    // Sample straight-line corridor threat & direct geometric distance across all mission legs
    double direct_cells = 0.0;
    double sampled_threat_sum = 0.0;
    std::size_t sampled_count = 0U;
    for (std::size_t i = 1U; i < waypoints.size(); ++i) {
      const GridPos a = waypoints[i - 1U];
      const GridPos b = waypoints[i];
      const double dx = static_cast<double>(b.x - a.x);
      const double dy = static_cast<double>(b.y - a.y);
      const double seg_len = std::hypot(dx, dy);
      direct_cells += seg_len;
      const int samples = std::max(2, static_cast<int>(std::ceil(seg_len * 2.0)));
      for (int s = 0; s <= samples; ++s) {
        const double u = static_cast<double>(s) / static_cast<double>(samples);
        const int gx = std::clamp(static_cast<int>(std::round(a.x + u * dx)), 0, map.width() - 1);
        const int gy = std::clamp(static_cast<int>(std::round(a.y + u * dy)), 0, map.height() - 1);
        sampled_threat_sum += map.threat_at({gx, gy});
        ++sampled_count;
      }
    }

    const double mean_corridor =
        (sampled_count > 0U) ? (sampled_threat_sum / static_cast<double>(sampled_count)) : 0.0;
    f.corridor_threat = std::clamp(mean_corridor / 4.0, 0.0, 1.0);

    const double safe_speed = (profile.cruise_speed_mps > 5.0) ? profile.cruise_speed_mps : 45.0;
    f.wind_ratio = std::clamp(profile.wind.speed_mps() / safe_speed, 0.0, 1.0);

    const double safe_cell_m = (profile.cell_size_m > 0.0) ? profile.cell_size_m : 250.0;
    const double safe_cap = (profile.fuel_capacity_kg > 0.0) ? profile.fuel_capacity_kg : 20.0;
    const double safe_burn =
        (profile.fuel_burn_kg_per_km >= 0.0) ? profile.fuel_burn_kg_per_km : 0.18;
    const double direct_km = (direct_cells * safe_cell_m) / 1000.0;
    f.fuel_tightness = std::clamp((direct_km * safe_burn) / safe_cap, 0.0, 1.0);

    f.popup_intensity = std::clamp(static_cast<double>(popup_count) / 2.0, 0.0, 1.0);
    f.map_scale = std::clamp(
        std::sqrt(static_cast<double>(map.width()) * static_cast<double>(map.height())) / 150.0,
        0.0, 1.0);
    return f;
  }

  [[nodiscard]] static std::array<double, kBasisDim> build_basis(
      const TacticalFeatures& f) noexcept {
    return {
        1.0,
        f.threat_density,
        f.corridor_threat,
        f.peak_threat,
        f.obstacle_density,
        f.wind_ratio,
        f.fuel_tightness,
        f.popup_intensity,
        f.map_scale,
        f.threat_density * f.corridor_threat,
        f.corridor_threat * f.popup_intensity,
        f.wind_ratio * f.fuel_tightness,
        f.map_scale * f.map_scale,
    };
  }

  [[nodiscard]] static std::string classify_regime(const TacticalFeatures& f) {
    if (f.popup_intensity >= 0.5 && f.threat_density >= 0.20) {
      return "Pop-Up Ambush SEAD";
    }
    if (f.wind_ratio >= 0.25 && f.fuel_tightness >= 0.18) {
      return "High-Wind Fuel-Constrained";
    }
    if (f.map_scale >= 0.72) {
      return "Large-Theater Fast Replan";
    }
    if (f.obstacle_density >= 0.16 && f.corridor_threat >= 0.18) {
      return "Terrain / Canyon Stealth";
    }
    if (f.corridor_threat >= 0.30 || f.threat_density >= 0.32) {
      return "Dense IADS Gauntlet";
    }
    return "Balanced Tactical";
  }

  [[nodiscard]] static PolicyPrediction predict(const GridMap& map,
                                                const std::vector<GridPos>& waypoints,
                                                const FlightProfile& profile,
                                                std::size_t popup_count = 0U) {
    PolicyPrediction out;
    out.features = extract_features(map, waypoints, profile, popup_count);
    const auto phi = build_basis(out.features);

    double raw_risk = 0.0;
    double raw_w = 0.0;
    for (std::size_t i = 0U; i < kBasisDim; ++i) {
      raw_risk += kRiskWeightBeta[i] * phi[i];
      raw_w += kHeuristicWeightBeta[i] * phi[i];
    }

    // Round cleanly to 0.5 increments for λ and 0.05 increments for w so UI sliders stay crisp
    const double clamped_risk = std::clamp(raw_risk, 1.5, 15.0);
    const double clamped_w = std::clamp(raw_w, 1.0, 1.6);
    out.risk_weight = std::round(clamped_risk * 2.0) / 2.0;
    out.heuristic_weight = std::round(clamped_w * 20.0) / 20.0;
    out.regime_label = classify_regime(out.features);
    return out;
  }
};

}  // namespace uav_planner
