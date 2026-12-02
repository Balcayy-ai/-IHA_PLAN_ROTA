# Tactical Policy Model Training & Held-Out Evaluation Report

> **Trained over `150` multi-regime tactical scenarios (`120` train / `30` unseen held-out test) via `2250` native C++20 solver/simulator rollouts in `8.80 s`.**

## 1. Model Architecture & Zero Train/Serve Skew
- **Feature Extractor (`TacticalPolicyModel::extract_features`):** 8 physical environment features extracted natively in C++20 (`< 0.05 ms`): `threat_density`, `corridor_threat`, `peak_threat`, `obstacle_density`, `wind_ratio`, `fuel_tightness`, `popup_intensity`, `map_scale`.
- **Basis Expansion (`13D`):** Linear + physical interaction terms (`threat_density × corridor_threat`, `corridor_threat × popup_intensity`, `wind_ratio × fuel_tightness`, `map_scale²`).
- **Optimization:** 5-fold Cross-Validated Ridge Regression (`α_λ = 20.0`, `α_w = 20.0`) predicting mission-optimal `(λ, w)` directly embedded as `constexpr` weights in `include/uav_planner/core/tactical_policy_model.hpp`.

## 2. Held-Out Test Set Benchmark (30 Unseen Scenarios Across 6 Regimes)

| Policy | Mean Utility Score | Mean P(Survive) | Mean Fuel Rem. | Mean Detour | Mean C++20 Solve |
| :--- | ---: | ---: | ---: | ---: | ---: |
| Naive Shortest (λ=0.0, w=1.0) | -65.56 | 14.4% | 82.1% | +2.2% | 0.95 ms |
| Fixed Static (λ=4.0, w=1.0) | 58.57 | 82.9% | 79.9% | +16.0% | 1.72 ms |
| Fixed High-Stealth (λ=12.0, w=1.0) | 61.77 | 84.3% | 79.7% | +17.7% | 1.28 ms |
| **Trained Policy Model (C++20)** | **61.74** | **84.3%** | 79.7% | +17.4% | 1.18 ms |
| Oracle Upper Bound | 63.04 | 84.3% | 79.8% | +17.2% | 0.39 ms |

## 3. Built-In 12 Tactical Scenarios — Trained Policy Predictions

| Scenario | Pred. λ | Pred. w | Model P(Survive) | Static (λ=4) P(Survive) | Fuel Rem. | C++20 Time |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `01_corridor_radar.scenario` | `8.5` | `1.20` | **100.0%** | 100.0% | 89.6% | 0.19 ms |
| `02_sam_gauntlet.scenario` | `8.5` | `1.20` | **78.5%** | 78.5% | 86.2% | 0.48 ms |
| `03_multi_waypoint.scenario` | `8.5` | `1.20` | **71.7%** | 71.7% | 82.5% | 0.24 ms |
| `04_stress_150x150.scenario` | `9.0` | `1.20` | **76.8%** | 76.8% | 46.3% | 4.23 ms |
| `05_terrain_masked_stealth.scenario` | `8.5` | `1.20` | **77.1%** | 77.1% | 86.1% | 0.49 ms |
| `06_dynamic_popup_ambush.scenario` | `8.5` | `1.20` | **100.0%** | 80.8% | 74.4% | 1.04 ms |
| `07_double_popup_gauntlet.scenario` | `8.5` | `1.20` | **94.8%** | 93.1% | 80.5% | 0.42 ms |
| `08_coastal_strait_ew_storm.scenario` | `8.5` | `1.20` | **98.1%** | 83.5% | 65.2% | 0.68 ms |
| `09_urban_canyon_recon_loop.scenario` | `8.5` | `1.20` | **96.5%** | 96.5% | 74.4% | 0.31 ms |
| `10_alpine_pass_triple_shadow.scenario` | `8.5` | `1.20` | **100.0%** | 84.9% | 82.1% | 0.71 ms |
| `11_sead_deep_strike_corridor.scenario` | `8.5` | `1.20` | **100.0%** | 66.1% | 76.0% | 1.16 ms |
| `12_night_swarm_valley_escape.scenario` | `8.5` | `1.20` | **71.8%** | 71.8% | 80.6% | 0.21 ms |
