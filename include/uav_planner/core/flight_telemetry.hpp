#pragma once

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "uav_planner/core/grid_map.hpp"
#include "uav_planner/core/grid_pos.hpp"

namespace uav_planner {

/// 2D horizontal wind vector in meters/second (+x = East, +y = South in grid coordinates).
struct WindVector {
  double vx_mps{0.0};
  double vy_mps{0.0};

  [[nodiscard]] double speed_mps() const noexcept { return std::hypot(vx_mps, vy_mps); }
  [[nodiscard]] bool is_calm() const noexcept { return speed_mps() < 1e-6; }
};

/// Physical UAV flight parameters for translating discrete grid results into real-world metrics.
struct FlightProfile {
  double cell_size_m{250.0};          ///< Physical ground size of one grid cell in meters.
  double cruise_speed_mps{45.0};      ///< Tactical UAV true airspeed in m/s (~162 km/h).
  double survival_alpha{0.08};        ///< Lethality exponent for P_survive = exp(-alpha * risk).
  double fuel_capacity_kg{20.0};      ///< Onboard usable fuel/energy budget (kg).
  double fuel_burn_kg_per_km{0.18};   ///< Nominal fuel burn rate in calm air (kg/km).
  WindVector wind{};                  ///< Ambient tactical wind field (m/s).

  /// Computes effective ground speed along unit direction (ux, uy), clamped safely above stall.
  [[nodiscard]] double ground_speed_mps(double ux, double uy) const noexcept {
    const double tas = (cruise_speed_mps > 5.0) ? cruise_speed_mps : 45.0;
    const double wind_along = wind.vx_mps * ux + wind.vy_mps * uy;
    return std::max(tas * 0.35, tas + wind_along);
  }

  /// Admissible directional wind cost multiplier >= 1.0:
  ///   k_wind(u) = (TAS + |W|) / ground_speed(u) >= 1.0
  /// Pure tailwind yields 1.0; headwind yields > 1.0 proportional to actual time/fuel penalty.
  [[nodiscard]] double wind_cost_multiplier(double ux, double uy) const noexcept {
    if (wind.is_calm()) {
      return 1.0;
    }
    const double tas = (cruise_speed_mps > 5.0) ? cruise_speed_mps : 45.0;
    const double max_gs = tas + wind.speed_mps();
    return std::max(1.0, max_gs / ground_speed_mps(ux, uy));
  }
};

/// Real-world tactical mission telemetry derived from a planned path.
struct FlightTelemetry {
  double distance_km{0.0};
  double smoothed_distance_km{0.0};
  double flight_time_sec{0.0};
  double fuel_used_kg{0.0};
  double fuel_remaining_pct{100.0};
  double survival_probability_pct{100.0};
  double exposed_path_pct{0.0};
  double max_elevation_m{0.0};

  [[nodiscard]] static FlightTelemetry compute(const GridMap& map,
                                               const std::vector<GridPos>& path,
                                               double grid_distance,
                                               double smoothed_distance,
                                               double cumulative_risk,
                                               const FlightProfile& profile = {}) noexcept {
    FlightTelemetry t;
    const double safe_cell_m = (profile.cell_size_m > 0.0) ? profile.cell_size_m : 250.0;
    const double safe_speed = (profile.cruise_speed_mps > 5.0) ? profile.cruise_speed_mps : 45.0;
    const double safe_alpha = (profile.survival_alpha >= 0.0) ? profile.survival_alpha : 0.08;
    const double safe_fuel_cap = (profile.fuel_capacity_kg > 0.0) ? profile.fuel_capacity_kg : 20.0;
    const double safe_burn =
        (profile.fuel_burn_kg_per_km >= 0.0) ? profile.fuel_burn_kg_per_km : 0.18;

    t.distance_km = (grid_distance * safe_cell_m) / 1000.0;
    const double eff_dist = (smoothed_distance > 0.0) ? smoothed_distance : grid_distance;
    t.smoothed_distance_km = (eff_dist * safe_cell_m) / 1000.0;

    // Integrate wind-adjusted flight time segment-by-segment when path is available
    if (path.size() >= 2) {
      double time_s = 0.0;
      for (std::size_t i = 1; i < path.size(); ++i) {
        const double dx = static_cast<double>(path[i].x - path[i - 1].x);
        const double dy = static_cast<double>(path[i].y - path[i - 1].y);
        const double seg_cells = std::hypot(dx, dy);
        if (seg_cells > 1e-9) {
          const double gs = profile.ground_speed_mps(dx / seg_cells, dy / seg_cells);
          time_s += (seg_cells * safe_cell_m) / gs;
        }
      }
      // Scale gently if smoothed trajectory shortened geometric distance
      if (grid_distance > 1e-6 && smoothed_distance > 0.0) {
        time_s *= (smoothed_distance / grid_distance);
      }
      t.flight_time_sec = time_s;
    } else {
      t.flight_time_sec = (eff_dist * safe_cell_m) / safe_speed;
    }

    // Fuel burned is proportional to airborne time * airspeed * burn rate
    const double air_distance_km = (t.flight_time_sec * safe_speed) / 1000.0;
    t.fuel_used_kg = air_distance_km * safe_burn;
    t.fuel_remaining_pct =
        std::clamp((1.0 - (t.fuel_used_kg / safe_fuel_cap)) * 100.0, 0.0, 100.0);

    t.survival_probability_pct =
        std::clamp(std::exp(-safe_alpha * std::max(0.0, cumulative_risk)) * 100.0, 0.0, 100.0);

    if (!path.empty()) {
      std::size_t exposed = 0;
      for (const GridPos& p : path) {
        if (map.threat_at(p) > 0.05) {
          ++exposed;
        }
        t.max_elevation_m = std::max(t.max_elevation_m, map.elevation_at(p));
      }
      t.exposed_path_pct =
          (100.0 * static_cast<double>(exposed)) / static_cast<double>(path.size());
    }
    return t;
  }

  [[nodiscard]] std::string format_ete() const {
    const int total_sec = static_cast<int>(std::round(std::max(0.0, flight_time_sec)));
    const int mins = total_sec / 60;
    const int secs = total_sec % 60;
    std::ostringstream oss;
    oss << std::setw(2) << std::setfill('0') << mins << ':' << std::setw(2) << std::setfill('0')
        << secs;
    return oss.str();
  }
};

}  // namespace uav_planner
