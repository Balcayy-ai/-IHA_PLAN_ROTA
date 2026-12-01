#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "==> [1/4] Building Release binary (CMake + Ninja)..."
if [[ ! -d build/release ]]; then
  cmake --preset release
fi
cmake --build --preset release

CLI="./build/release/uav_planner_cli"

echo "==> [2/4] Rendering realistic tactical GCS SVG showcases..."

# 1. Terrain-Masked Stealth Infiltration (Mountain Ridge Radar Shadow Exploitation)
"$CLI" \
  --scenario scenarios/05_terrain_masked_stealth.scenario \
  --algo astar --heuristic octile --smooth --no-color \
  --export-svg docs/assets/terrain_masked_stealth.svg \
  --export-json outputs/terrain_masked_stealth.json

# 2. Multi-Profile Risk / Survivability Overlay (Aggressive vs Balanced vs Stealth)
"$CLI" \
  --scenario scenarios/01_corridor_radar.scenario \
  --algo astar --heuristic octile --risk-sweep 0.0,1.5,8.0 --smooth --no-color \
  --export-pareto-svg docs/assets/pareto_risk_profiles.svg

# 3. Dijkstra vs A* Search-Space Pruning Comparison on Topographic SAM Gauntlet
"$CLI" \
  --scenario scenarios/02_sam_gauntlet.scenario \
  --algo astar --heuristic octile --risk-weight 1.5 --smooth --compare --no-color \
  --export-compare-svg docs/assets/dijkstra_vs_astar.svg \
  --export-svg docs/assets/sam_gauntlet_route.svg

# 4. Multi-Waypoint ISR Reconnaissance Sortie
"$CLI" \
  --scenario scenarios/03_multi_waypoint.scenario \
  --algo astar --heuristic octile --smooth --no-color \
  --export-svg docs/assets/multi_waypoint_isr.svg \
  --export-json outputs/multi_waypoint_isr.json

# 5. Closed-Loop Dynamic Pop-Up SAM Ambush Simulation Under Crosswind
"$CLI" \
  --scenario scenarios/06_dynamic_popup_ambush.scenario \
  --algo astar --heuristic octile --no-color \
  --export-sim-svg docs/assets/dynamic_popup_replan.svg \
  --export-json outputs/dynamic_popup.json

echo "==> [3/5] Generating empirical Pareto & Big-O scaling chart SVG..."
python3 scripts/analyze_mission_telemetry.py \
  --cli "$CLI" \
  --scenario scenarios/01_corridor_radar.scenario \
  --output-svg docs/assets/performance_and_pareto_chart.svg

echo "==> [4/5] Running 50-Case Monte Carlo Simulation Training & Calibration Dashboard..."
python3 scripts/train_and_calibrate_50_cases.py \
  --cli "$CLI" \
  --out-svg docs/assets/simulation_50_cases_dashboard.svg \
  --out-md docs/CALIBRATION_50_CASES.md

echo "==> [5/5] Validating XML integrity of all generated SVGs..."
python3 - <<'PY'
import glob
import xml.etree.ElementTree as ET
from pathlib import Path

svgs = sorted(glob.glob("docs/assets/*.svg"))
assert svgs, "No SVG assets found!"
for path in svgs:
    ET.parse(path)
    size_kb = Path(path).stat().st_size / 1024.0
    print(f"  [OK] {path} ({size_kb:.1f} KB)")
PY

echo "All tactical SVG showcases refreshed successfully."
