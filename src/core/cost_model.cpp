#include "uav_planner/core/cost_model.hpp"

#include <cmath>
#include <stdexcept>

namespace uav_planner {

CostModel::CostModel(double risk_weight, FlightProfile flight_profile)
    : risk_weight_(risk_weight), flight_profile_(flight_profile) {
  if (!std::isfinite(risk_weight) || risk_weight < 0.0) {
    throw std::invalid_argument("CostModel risk_weight must be finite and non-negative.");
  }
}

double CostModel::step_cost(const GridMap& map,
                            GridPos from,
                            GridPos to,
                            double step_distance) const noexcept {
  double wind_mult = 1.0;
  if (!flight_profile_.wind.is_calm() && step_distance > 1e-9) {
    const double ux = static_cast<double>(to.x - from.x) / step_distance;
    const double uy = static_cast<double>(to.y - from.y) / step_distance;
    wind_mult = flight_profile_.wind_cost_multiplier(ux, uy);
  }
  return step_distance * (map.base_cost_at(to) * wind_mult + risk_weight_ * map.threat_at(to));
}

double CostModel::step_risk(const GridMap& map,
                            GridPos to,
                            double step_distance) const noexcept {
  return step_distance * map.threat_at(to);
}

double CostModel::min_unit_cost(const GridMap& map) const noexcept {
  return map.min_base_cost();
}

}  // namespace uav_planner
