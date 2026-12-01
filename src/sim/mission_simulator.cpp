#include "uav_planner/sim/mission_simulator.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "uav_planner/algorithms/mission_planner.hpp"
#include "uav_planner/algorithms/path_smoother.hpp"

namespace uav_planner {

namespace {

double compute_path_risk(const GridMap& map, const std::vector<GridPos>& path) noexcept {
  double total_risk = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double d = std::hypot(static_cast<double>(path[i].x - path[i - 1].x),
                                static_cast<double>(path[i].y - path[i - 1].y));
    total_risk += d * map.threat_at(path[i]);
  }
  return total_risk;
}

}  // namespace

SimulationResult DynamicMissionSimulator::simulate(
    const GridMap& initial_map,
    const std::vector<GridPos>& waypoints,
    const std::vector<PopupThreatEvent>& popup_events,
    const IPathPlanner& planner,
    const PlanConfig& config) {
  SimulationResult sim;
  sim.final_map = initial_map;
  sim.requested_waypoints = waypoints;
  sim.algorithm_name = std::string(planner.name());

  if (waypoints.size() < 2) {
    sim.status = PlanStatus::InvalidConfig;
    return sim;
  }

  // 1. Pre-flight planning over known threats
  const MissionResult preflight =
      MissionPlanner::plan_mission(sim.final_map, waypoints, planner, config, false);
  sim.algorithm_name = preflight.algorithm_name;
  sim.total_compute_us += preflight.total_metrics.runtime_us;
  sim.total_nodes_expanded += preflight.total_metrics.nodes_expanded;

  if (!preflight.found() || preflight.stitched_path.empty()) {
    sim.status = preflight.status;
    return sim;
  }

  sim.initial_path = preflight.stitched_path;

  // Track which pop-up threats have already activated
  std::vector<bool> activated(popup_events.size(), false);
  const std::size_t initial_steps = std::max<std::size_t>(1U, sim.initial_path.size() - 1U);

  // Active route buffer and remaining mission waypoints
  std::vector<GridPos> active_path = sim.initial_path;
  std::size_t active_idx = 0;
  std::size_t next_wp_idx = 1;  // Index into `waypoints` of next unvisited mission waypoint

  sim.flown_path.push_back(active_path.front());
  sim.max_cell_risk = sim.final_map.threat_at(active_path.front());

  const std::size_t max_sim_steps = sim.final_map.cell_count() * 2U + 100U;
  std::size_t step_counter = 0;

  while (active_idx + 1 < active_path.size() && step_counter < max_sim_steps) {
    const GridPos prev = active_path[active_idx];
    const GridPos next = active_path[active_idx + 1];
    ++active_idx;
    ++step_counter;

    const double step_dist =
        std::hypot(static_cast<double>(next.x - prev.x), static_cast<double>(next.y - prev.y));
    sim.flown_path.push_back(next);
    sim.total_grid_distance += step_dist;
    const double cell_threat = sim.final_map.threat_at(next);
    sim.cumulative_risk += step_dist * cell_threat;
    sim.max_cell_risk = std::max(sim.max_cell_risk, cell_threat);

    // Advance next mission waypoint index whenever reached
    while (next_wp_idx < waypoints.size() && next == waypoints[next_wp_idx]) {
      ++next_wp_idx;
    }
    if (next_wp_idx >= waypoints.size()) {
      break;
    }

    // Check if any hidden pop-up threat activates at current flight progress
    const double progress =
        std::min(1.0, static_cast<double>(step_counter) / static_cast<double>(initial_steps));

    bool threat_triggered = false;
    std::string triggered_ids;
    for (std::size_t e = 0; e < popup_events.size(); ++e) {
      if (!activated[e] && progress >= popup_events[e].trigger_progress_ratio) {
        activated[e] = true;
        sim.final_map.add_threat(popup_events[e].threat);
        threat_triggered = true;
        if (!triggered_ids.empty()) {
          triggered_ids += "+";
        }
        triggered_ids += popup_events[e].threat.id;
      }
    }

    if (threat_triggered) {
      // Build remaining waypoint list starting from current airborne position
      std::vector<GridPos> remaining_wps;
      remaining_wps.reserve(waypoints.size() - next_wp_idx + 1U);
      remaining_wps.push_back(next);
      for (std::size_t w = next_wp_idx; w < waypoints.size(); ++w) {
        remaining_wps.push_back(waypoints[w]);
      }

      const MissionResult replan =
          MissionPlanner::plan_mission(sim.final_map, remaining_wps, planner, config, false);

      sim.total_compute_us += replan.total_metrics.runtime_us;
      sim.total_nodes_expanded += replan.total_metrics.nodes_expanded;

      sim.replan_events.push_back(ReplanEventLog{
          triggered_ids,
          next,
          step_counter,
          replan.total_metrics.runtime_us,
          replan.total_metrics.nodes_expanded,
          replan.found(),
      });

      if (!replan.found() || replan.stitched_path.empty()) {
        sim.status = replan.status;
        return sim;
      }

      active_path = replan.stitched_path;
      active_idx = 0;
    }
  }

  // Ensure any unactivated pop-up threats are reflected only if triggered (baseline comparison uses
  // final_map so we measure exact risk difference had the UAV blindly flown initial_path).
  sim.baseline_risk_without_replan = compute_path_risk(sim.final_map, sim.initial_path);
  const double safe_alpha =
      (config.flight_profile.survival_alpha >= 0.0) ? config.flight_profile.survival_alpha : 0.08;
  sim.baseline_survive_without_replan_pct =
      std::clamp(std::exp(-safe_alpha * sim.baseline_risk_without_replan) * 100.0, 0.0, 100.0);

  // Smooth each causal flight segment separately between replan events so the UAV never
  // "retroactively" bends its historical path before a pop-up radar actually activated.
  if (sim.replan_events.empty()) {
    sim.smoothed_flown_path = PathSmoother::smooth_line_of_sight(sim.final_map, sim.flown_path);
  } else {
    std::vector<std::size_t> split_indices;
    split_indices.push_back(0U);
    for (const auto& evt : sim.replan_events) {
      if (evt.step_index > split_indices.back() && evt.step_index < sim.flown_path.size()) {
        split_indices.push_back(evt.step_index);
      }
    }
    if (split_indices.back() != sim.flown_path.size() - 1U) {
      split_indices.push_back(sim.flown_path.size() - 1U);
    }

    for (std::size_t s = 0; s + 1 < split_indices.size(); ++s) {
      const std::size_t i0 = split_indices[s];
      const std::size_t i1 = split_indices[s + 1];
      std::vector<GridPos> seg(sim.flown_path.begin() + static_cast<std::ptrdiff_t>(i0),
                               sim.flown_path.begin() + static_cast<std::ptrdiff_t>(i1) + 1);
      // Pre-replan historical segments were flown before the pop-up existed, so use initial_map
      const GridMap& seg_map = (s == 0) ? initial_map : sim.final_map;
      const std::vector<GridPos> smooth_seg = PathSmoother::smooth_line_of_sight(seg_map, seg);
      const std::size_t start_k = sim.smoothed_flown_path.empty() ? 0U : 1U;
      for (std::size_t k = start_k; k < smooth_seg.size(); ++k) {
        sim.smoothed_flown_path.push_back(smooth_seg[k]);
      }
    }
  }
  const double smooth_len = PathSmoother::polyline_length(sim.smoothed_flown_path);
  sim.telemetry =
      FlightTelemetry::compute(sim.final_map, sim.flown_path, sim.total_grid_distance, smooth_len,
                               sim.cumulative_risk, config.flight_profile);

  sim.status = (sim.flown_path.back() == waypoints.back()) ? PlanStatus::Found
                                                           : PlanStatus::Unreachable;
  return sim;
}

}  // namespace uav_planner
