#pragma once

#include <string>
#include <string_view>

#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/plan_types.hpp"
#include "uav_planner/core/flight_telemetry.hpp"
#include "uav_planner/core/grid_map.hpp"

namespace uav_planner {

/// Zero-dependency pure C++20 STL JSON telemetry/mission report exporter.
class JsonExporter {
 public:
  [[nodiscard]] static std::string to_json(std::string_view scenario_name,
                                           const MissionResult& mission,
                                           double risk_weight,
                                           MovementModel movement,
                                           const FlightTelemetry* telemetry = nullptr);

  [[nodiscard]] static bool write_to_file(const std::string& path,
                                          std::string_view scenario_name,
                                          const MissionResult& mission,
                                          double risk_weight,
                                          MovementModel movement,
                                          const FlightTelemetry* telemetry = nullptr);
};

}  // namespace uav_planner
