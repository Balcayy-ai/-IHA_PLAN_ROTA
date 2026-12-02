#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "uav_planner/app/engine_rpc.hpp"
#include "uav_planner/core/tactical_policy_model.hpp"
#include "uav_planner/io/mini_json.hpp"

namespace uav_planner {
namespace {

TEST(EngineRpcTest, MiniJsonParsesNestedObjectsArraysAndEscapes) {
  const JsonValue root = JsonValue::parse(
      R"({"id": 7, "ok": true, "name": "SAM \"A\"", "arr": [1, -2.5, null, false]})");
  ASSERT_TRUE(root.is_object());
  EXPECT_EQ(root.at("id").as_int(), 7);
  EXPECT_TRUE(root.at("ok").as_bool());
  EXPECT_EQ(root.at("name").as_string(), "SAM \"A\"");
  ASSERT_EQ(root.at("arr").as_array().size(), 4U);
  EXPECT_DOUBLE_EQ(root.at("arr").as_array()[1].as_double(), -2.5);
  EXPECT_TRUE(root.at("arr").as_array()[2].is_null());
  EXPECT_FALSE(root.at("arr").as_array()[3].as_bool());
}

TEST(EngineRpcTest, PingPlanSimulateAndErrorHandlingReturnValidJson) {
  // 1. Ping
  const JsonValue ping = JsonValue::parse(EngineRpcServer::handle_request(R"({"id":1,"cmd":"ping"})"));
  EXPECT_TRUE(ping.at("ok").as_bool());
  EXPECT_EQ(ping.at("id").as_int(), 1);
  EXPECT_EQ(ping.at("result").at("cpp_standard").as_string(), "C++20");

  // 2. Plan with ridge, masked radar, and comparison enabled
  const std::string plan_req = R"({
    "id": 2,
    "cmd": "plan",
    "scene": {
      "name": "RPC Test",
      "width": 24,
      "height": 14,
      "clearance": 1,
      "waypoints": [{"x": 2, "y": 7}, {"x": 21, "y": 7}],
      "elevation_ridges": [{"x1": 11, "y1": 3, "x2": 11, "y2": 10, "width": 2.0, "peak_m": 2400, "climb_cost": 0.2, "ceiling_nfz_m": 2050}],
      "threats": [{"id": "SAM-1", "x": 14, "y": 7, "radius": 6.0, "intensity": 5.0, "falloff": "gaussian", "masked": true}]
    },
    "config": {"algorithm": "astar", "heuristic": "octile", "risk_weight": 5.0, "smooth": true, "compare": true}
  })";
  const JsonValue plan_res = JsonValue::parse(EngineRpcServer::handle_request(plan_req));
  ASSERT_TRUE(plan_res.at("ok").as_bool());
  EXPECT_EQ(plan_res.at("result").at("status").as_string(), "Found");
  EXPECT_GT(plan_res.at("result").at("path").as_array().size(), 2U);
  EXPECT_EQ(plan_res.at("result").at("step_telemetry").as_array().size(),
            plan_res.at("result").at("path").as_array().size());
  EXPECT_EQ(plan_res.at("result").at("map").at("radar_polygons").as_array().size(), 1U);
  EXPECT_FALSE(plan_res.at("result").at("map").at("radar_polygons").as_array()[0]
                   .at("is_popup")
                   .as_bool());
  EXPECT_GE(plan_res.at("result").at("comparison").as_array().size(), 3U);

  // 3. Dynamic Pop-Up Simulate
  const std::string sim_req = R"({
    "id": 3,
    "cmd": "simulate",
    "scene": {
      "width": 26,
      "height": 14,
      "waypoints": [{"x": 2, "y": 7}, {"x": 23, "y": 7}],
      "popup_threats": [{"trigger": 0.30, "threat": {"id": "SA-15", "x": 15, "y": 7, "radius": 5.5, "intensity": 6.5, "falloff": "gaussian", "masked": false}}]
    },
    "config": {"algorithm": "astar", "risk_weight": 7.0}
  })";
  const JsonValue sim_res = JsonValue::parse(EngineRpcServer::handle_request(sim_req));
  ASSERT_TRUE(sim_res.at("ok").as_bool());
  EXPECT_EQ(sim_res.at("result").at("status").as_string(), "Found");
  EXPECT_EQ(sim_res.at("result").at("replan_events").as_array().size(), 1U);
  EXPECT_EQ(sim_res.at("result").at("step_telemetry").as_array().size(),
            sim_res.at("result").at("flown_path").as_array().size());
  ASSERT_EQ(sim_res.at("result").at("map").at("radar_polygons").as_array().size(), 1U);
  EXPECT_TRUE(sim_res.at("result").at("map").at("radar_polygons").as_array()[0]
                  .at("is_popup")
                  .as_bool());
  EXPECT_GT(sim_res.at("result").at("map").at("radar_polygons").as_array()[0]
                .at("trigger_step")
                .as_int(),
            0);

  // 4. Trained TacticalPolicyModel RPC recommendation
  const std::string rec_req = R"({
    "id": 4,
    "cmd": "recommend_policy",
    "scene": {
      "width": 60,
      "height": 34,
      "waypoints": [{"x": 3, "y": 17}, {"x": 56, "y": 17}],
      "flight_profile": {"wind_vx": -12.0, "wind_vy": 6.0, "cruise_speed_mps": 45.0, "fuel_capacity_kg": 18.0, "fuel_burn_kg_per_km": 0.22},
      "threats": [{"id": "SAM-1", "x": 30, "y": 17, "radius": 9.0, "intensity": 6.5, "falloff": "gaussian", "masked": true}],
      "popup_threats": [{"trigger": 0.30, "threat": {"id": "SA-15", "x": 42, "y": 17, "radius": 8.0, "intensity": 7.0, "falloff": "gaussian", "masked": true}}]
    }
  })";
  const JsonValue rec_res = JsonValue::parse(EngineRpcServer::handle_request(rec_req));
  ASSERT_TRUE(rec_res.at("ok").as_bool());
  EXPECT_GE(rec_res.at("result").at("trained_scenarios").as_int(), 100);
  EXPECT_GE(rec_res.at("result").at("risk_weight").as_double(), 1.5);
  EXPECT_LE(rec_res.at("result").at("risk_weight").as_double(), 15.0);
  EXPECT_GE(rec_res.at("result").at("heuristic_weight").as_double(), 1.0);
  EXPECT_LE(rec_res.at("result").at("heuristic_weight").as_double(), 1.6);
  ASSERT_EQ(rec_res.at("result").at("features").as_array().size(), 8U);
  for (const auto& fv : rec_res.at("result").at("features").as_array()) {
    EXPECT_GE(fv.as_double(), 0.0);
    EXPECT_LE(fv.as_double(), 1.0);
  }
  EXPECT_GE(TacticalPolicyModel::kTrainingRollouts, 1000);

  // 5. Malformed JSON returns structured error instead of crashing
  const JsonValue err = JsonValue::parse(EngineRpcServer::handle_request("{bad json"));
  EXPECT_FALSE(err.at("ok").as_bool());
  EXPECT_TRUE(err.contains("error"));
}

}  // namespace
}  // namespace uav_planner
