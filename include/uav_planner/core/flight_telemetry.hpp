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

/// Physical UAV flight parameters for translating discrete grid results into real-world metrics.
struct FlightProfile {
  double cell_size_m{250.0};      ///< Physical ground size of one grid cell in meters.
  double cruise_speed_mps{45.0};  ///< Tactical UAV cruise airspeed in m/s (~162 km/h).
  double survival_alpha{0.08};    ///< Lethality exponent for P_survive = exp(-alpha * risk).
};

/// Real-world tactical mission telemetry derived from a planned path.
struct FlightTelemetry {
  double distance_km{0.0};
  double smoothed_distance_km{0.0};
  double flight_time_sec{0.0};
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
    const double safe_speed = (profile.cruise_speed_mps > 0.0) ? profile.cruise_speed_mps : 45.0;
    const double safe_alpha = (profile.survival_alpha >= 0.0) ? profile.survival_alpha : 0.08;

    t.distance_km = (grid_distance * safe_cell_m) / 1000.0;
    const double eff_dist = (smoothed_distance > 0.0) ? smoothed_distance : grid_distance;
    t.smoothed_distance_km = (eff_dist * safe_cell_m) / 1000.0;
    t.flight_time_sec = (eff_dist * safe_cell_m) / safe_speed;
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
