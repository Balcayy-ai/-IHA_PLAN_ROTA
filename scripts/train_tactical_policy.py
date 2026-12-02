#!/usr/bin/env python3
"""Train the C++20 TacticalPolicyModel over 150 diverse UAV tactical scenarios.

Zero external dependencies (Python standard library only). Uses the compiled native
C++20 `uav_planner_cli --engine-rpc` worker for both bit-exact feature extraction
and ~2,250+ native solver/simulator rollouts, fits a cross-validated Ridge Regression
policy model predicting optimal (risk_weight λ, heuristic_weight w), evaluates on a
30-scenario held-out test split, and writes the learned weights directly into
`include/uav_planner/core/tactical_policy_model.hpp`.
"""

from __future__ import annotations

import glob
import json
import math
import os
import random
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BIN = REPO_ROOT / "build" / "release" / "uav_planner_cli"
POLICY_HEADER = REPO_ROOT / "include" / "uav_planner" / "core" / "tactical_policy_model.hpp"
REPORT_PATH = REPO_ROOT / "docs" / "MODEL_TRAINING_REPORT.md"
RESULTS_JSON = REPO_ROOT / "outputs" / "model_training_results.json"

# Candidate (risk_weight, heuristic_weight) policy grid (15 policies per scenario)
CANDIDATE_POLICIES: list[tuple[float, float]] = [
    (1.5, 1.0),
    (3.0, 1.0),
    (5.0, 1.0),
    (7.0, 1.0),
    (9.0, 1.0),
    (11.5, 1.0),
    (14.0, 1.0),
    (3.5, 1.2),
    (6.5, 1.2),
    (9.5, 1.2),
    (12.5, 1.2),
    (4.5, 1.4),
    (7.5, 1.4),
    (10.5, 1.4),
    (13.5, 1.5),
]


class RpcClient:
    """Persistent NDJSON client driving the native C++20 engine."""

    def __init__(self, binary_path: Path) -> None:
        self.proc = subprocess.Popen(
            [str(binary_path), "--engine-rpc"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.next_id = 1

    def call(self, cmd: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        req = {"id": self.next_id, "cmd": cmd}
        self.next_id += 1
        if payload:
            req.update(payload)
        assert self.proc.stdin is not None and self.proc.stdout is not None
        self.proc.stdin.write(json.dumps(req) + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            stderr_out = self.proc.stderr.read() if self.proc.stderr else ""
            raise RuntimeError(f"C++20 engine exited unexpectedly: {stderr_out}")
        resp = json.loads(line)
        if not resp.get("ok"):
            raise RuntimeError(f"Engine RPC error ({cmd}): {resp.get('error')}")
        return resp["result"]

    def close(self) -> None:
        if self.proc.stdin:
            self.proc.stdin.close()
        self.proc.wait(timeout=5)


def make_procedural_scene(regime: str, rng: random.Random, idx: int) -> dict[str, Any]:
    """Generate a physically valid, tactically distinct scenario for one of 6 regimes."""
    if regime == "large_theater":
        w = rng.choice([96, 112, 128])
        h = rng.choice([56, 64, 74])
    elif regime == "urban_canyon":
        w = rng.randint(52, 66)
        h = rng.randint(30, 38)
    else:
        w = rng.randint(54, 72)
        h = rng.randint(30, 40)

    start = {"x": 3, "y": rng.randint(6, h - 7)}
    goal = {"x": w - 4, "y": rng.randint(6, h - 7)}
    waypoints = [start, goal]

    cell_size_m = 250.0
    cruise_speed = rng.uniform(42.0, 52.0)
    fuel_cap = rng.uniform(17.0, 24.0)
    fuel_burn = rng.uniform(0.18, 0.23)
    wind_vx = rng.uniform(-6.0, 6.0)
    wind_vy = rng.uniform(-5.0, 5.0)

    nfz_rects: list[dict[str, Any]] = []
    nfz_circles: list[dict[str, Any]] = []
    hills: list[dict[str, Any]] = []
    ridges: list[dict[str, Any]] = []
    threats: list[dict[str, Any]] = []
    popups: list[dict[str, Any]] = []

    if regime == "alpine_stealth":
        # 2-3 mountain ridges casting LOS radar shadows + 3-5 masked SAM/EW emitters
        for r_i in range(rng.randint(2, 3)):
            rx1 = int(w * (0.22 + 0.24 * r_i)) + rng.randint(-3, 3)
            ry1 = rng.randint(6, h - 10)
            rx2 = min(w - 8, rx1 + rng.randint(7, 13))
            ry2 = max(4, min(h - 5, ry1 + rng.randint(-5, 6)))
            ridges.append(
                {
                    "x1": rx1,
                    "y1": ry1,
                    "x2": rx2,
                    "y2": ry2,
                    "width": round(rng.uniform(2.1, 2.5), 2),
                    "peak_m": round(rng.uniform(2400.0, 2650.0), 1),
                    "climb_cost": 0.20,
                    "ceiling_nfz_m": 2050.0,
                }
            )
        for _ in range(rng.randint(2, 3)):
            hills.append(
                {
                    "x": rng.randint(8, w - 9),
                    "y": rng.randint(5, h - 6),
                    "radius": round(rng.uniform(5.0, 7.0), 1),
                    "peak_m": round(rng.uniform(1200.0, 1550.0), 1),
                    "climb_cost": 0.14,
                    "ceiling_nfz_m": 0.0,
                }
            )
        for t_i in range(rng.randint(3, 5)):
            threats.append(
                {
                    "id": f"SAM-{t_i + 1}",
                    "x": rng.randint(int(w * 0.18), int(w * 0.85)),
                    "y": rng.randint(4, h - 5),
                    "radius": round(rng.uniform(7.5, 12.0), 1),
                    "intensity": round(rng.uniform(4.2, 6.8), 1),
                    "falloff": rng.choice(["gaussian", "inverse_square"]),
                    "masked": True,
                }
            )

    elif regime == "popup_ambush":
        # Alpine cover + static radars + 1 or 2 mid-flight pop-up SAMs near direct corridor
        wind_vx = rng.uniform(-11.0, 10.0)
        wind_vy = rng.uniform(-7.0, 7.0)
        for r_i in range(2):
            rx1 = int(w * (0.26 + 0.30 * r_i))
            ry1 = rng.randint(6, h - 10)
            ridges.append(
                {
                    "x1": rx1,
                    "y1": ry1,
                    "x2": min(w - 8, rx1 + rng.randint(7, 11)),
                    "y2": max(5, min(h - 6, ry1 + rng.randint(-4, 5))),
                    "width": 2.3,
                    "peak_m": 2500.0,
                    "climb_cost": 0.20,
                    "ceiling_nfz_m": 2050.0,
                }
            )
        for t_i in range(rng.randint(2, 4)):
            threats.append(
                {
                    "id": f"IADS-{t_i + 1}",
                    "x": rng.randint(int(w * 0.2), int(w * 0.85)),
                    "y": rng.choice([rng.randint(3, 8), rng.randint(h - 9, h - 4)]),
                    "radius": round(rng.uniform(7.0, 9.5), 1),
                    "intensity": round(rng.uniform(4.0, 5.8), 1),
                    "falloff": rng.choice(["gaussian", "inverse_square"]),
                    "masked": True,
                }
            )
        n_pop = rng.choice([1, 2])
        for p_i in range(n_pop):
            frac = 0.48 if n_pop == 1 else (0.42 if p_i == 0 else 0.72)
            trig = 0.26 if n_pop == 1 else (0.20 if p_i == 0 else 0.54)
            px = int(start["x"] + frac * (goal["x"] - start["x"])) + rng.randint(-3, 3)
            py = int(start["y"] + frac * (goal["y"] - start["y"])) + rng.randint(-3, 3)
            popups.append(
                {
                    "trigger": round(trig + rng.uniform(-0.03, 0.03), 2),
                    "threat": {
                        "id": f"POPUP-{p_i + 1}",
                        "x": max(8, min(w - 8, px)),
                        "y": max(4, min(h - 5, py)),
                        "radius": round(rng.uniform(7.0, 9.0), 1),
                        "intensity": round(rng.uniform(6.4, 7.8), 1),
                        "falloff": "gaussian",
                        "masked": True,
                    },
                }
            )

    elif regime == "storm_tight_fuel":
        # Strong headwind/crosswind + tight fuel capacity + moderate threats
        wind_vx = rng.uniform(-17.0, -10.0)
        wind_vy = rng.uniform(-11.0, 11.0)
        cruise_speed = rng.uniform(41.0, 46.0)
        fuel_cap = rng.uniform(9.5, 13.5)
        fuel_burn = rng.uniform(0.24, 0.30)
        for _ in range(rng.randint(1, 2)):
            nfz_circles.append(
                {
                    "x": rng.randint(14, w - 14),
                    "y": rng.randint(6, h - 7),
                    "radius": round(rng.uniform(1.8, 2.8), 1),
                }
            )
        for t_i in range(rng.randint(2, 4)):
            threats.append(
                {
                    "id": f"NAVAL-{t_i + 1}",
                    "x": rng.randint(int(w * 0.2), int(w * 0.85)),
                    "y": rng.randint(5, h - 6),
                    "radius": round(rng.uniform(6.5, 9.5), 1),
                    "intensity": round(rng.uniform(3.2, 5.2), 1),
                    "falloff": rng.choice(["gaussian", "linear", "inverse_square"]),
                    "masked": True,
                }
            )
        if rng.random() < 0.45:
            popups.append(
                {
                    "trigger": round(rng.uniform(0.24, 0.36), 2),
                    "threat": {
                        "id": "FRIGATE-SAM",
                        "x": int(w * 0.55),
                        "y": int((start["y"] + goal["y"]) / 2),
                        "radius": round(rng.uniform(7.5, 9.0), 1),
                        "intensity": round(rng.uniform(5.8, 7.0), 1),
                        "falloff": "gaussian",
                        "masked": True,
                    },
                }
            )

    elif regime == "urban_canyon":
        # Rectangular NFZ urban airspace + 1-2 intermediate waypoints + EW/SHORAD
        mid_wp = {
            "x": rng.randint(int(w * 0.35), int(w * 0.65)),
            "y": rng.randint(5, h - 6),
        }
        waypoints = [start, mid_wp, goal]
        for b_i in range(rng.randint(3, 5)):
            bx = rng.randint(10, w - 15)
            by = rng.randint(5, h - 13)
            bw = rng.randint(3, 6)
            bh = rng.randint(4, 8)
            # Keep safe margin from waypoints
            if all(
                not (bx - 2 <= wp["x"] <= bx + bw + 2 and by - 2 <= wp["y"] <= by + bh + 2)
                for wp in waypoints
            ):
                nfz_rects.append({"x_min": bx, "y_min": by, "x_max": bx + bw, "y_max": by + bh})
        for t_i in range(rng.randint(3, 4)):
            threats.append(
                {
                    "id": f"EW-{t_i + 1}",
                    "x": rng.randint(12, w - 10),
                    "y": rng.randint(4, h - 5),
                    "radius": round(rng.uniform(6.0, 8.5), 1),
                    "intensity": round(rng.uniform(3.5, 5.5), 1),
                    "falloff": rng.choice(["inverse_square", "gaussian"]),
                    "masked": True,
                }
            )
        if rng.random() < 0.5:
            popups.append(
                {
                    "trigger": round(rng.uniform(0.28, 0.42), 2),
                    "threat": {
                        "id": "SHORAD-1",
                        "x": max(8, min(w - 8, int((mid_wp["x"] + goal["x"]) / 2))),
                        "y": max(4, min(h - 5, int((mid_wp["y"] + goal["y"]) / 2))),
                        "radius": 7.5,
                        "intensity": 6.5,
                        "falloff": "gaussian",
                        "masked": True,
                    },
                }
            )

    elif regime == "dense_iads":
        # Heavy overlapping SAM kill-box across the center of the theater
        for t_i in range(rng.randint(5, 8)):
            threats.append(
                {
                    "id": f"S400-{t_i + 1}",
                    "x": rng.randint(int(w * 0.16), int(w * 0.86)),
                    "y": rng.randint(4, h - 5),
                    "radius": round(rng.uniform(8.0, 12.5), 1),
                    "intensity": round(rng.uniform(5.2, 8.0), 1),
                    "falloff": rng.choice(["gaussian", "inverse_square"]),
                    "masked": rng.random() < 0.7,
                }
            )
        for _ in range(rng.randint(1, 2)):
            nfz_circles.append(
                {
                    "x": rng.randint(16, w - 16),
                    "y": rng.randint(7, h - 8),
                    "radius": round(rng.uniform(2.0, 3.0), 1),
                }
            )

    else:  # large_theater
        # High-resolution 96x56 .. 128x74 theater testing latency + survivability balance
        fuel_cap = rng.uniform(28.0, 38.0)
        for r_i in range(3):
            rx1 = int(w * (0.20 + 0.25 * r_i))
            ry1 = rng.randint(10, h - 14)
            ridges.append(
                {
                    "x1": rx1,
                    "y1": ry1,
                    "x2": min(w - 10, rx1 + rng.randint(10, 18)),
                    "y2": max(8, min(h - 9, ry1 + rng.randint(-8, 8))),
                    "width": 2.8,
                    "peak_m": 2550.0,
                    "climb_cost": 0.20,
                    "ceiling_nfz_m": 2050.0,
                }
            )
        for t_i in range(rng.randint(6, 9)):
            threats.append(
                {
                    "id": f"LR-SAM-{t_i + 1}",
                    "x": rng.randint(int(w * 0.15), int(w * 0.88)),
                    "y": rng.randint(6, h - 7),
                    "radius": round(rng.uniform(10.0, 16.0), 1),
                    "intensity": round(rng.uniform(4.8, 7.2), 1),
                    "falloff": rng.choice(["gaussian", "inverse_square"]),
                    "masked": True,
                }
            )
        if rng.random() < 0.5:
            popups.append(
                {
                    "trigger": 0.30,
                    "threat": {
                        "id": "MOBILE-SAM",
                        "x": int(w * 0.52),
                        "y": int((start["y"] + goal["y"]) / 2),
                        "radius": 12.0,
                        "intensity": 7.0,
                        "falloff": "gaussian",
                        "masked": True,
                    },
                }
            )

    return {
        "name": f"Procedural {regime} #{idx:03d}",
        "description": f"Synthetic {regime} calibration theater",
        "width": w,
        "height": h,
        "clearance": 1,
        "default_risk_weight": 6.0,
        "flight_profile": {
            "cell_size_m": cell_size_m,
            "cruise_speed_mps": round(cruise_speed, 1),
            "survival_alpha": 0.08,
            "fuel_capacity_kg": round(fuel_cap, 1),
            "fuel_burn_kg_per_km": round(fuel_burn, 3),
            "wind_vx": round(wind_vx, 1),
            "wind_vy": round(wind_vy, 1),
        },
        "waypoints": waypoints,
        "nfz_rects": nfz_rects,
        "nfz_circles": nfz_circles,
        "elevation_hills": hills,
        "elevation_ridges": ridges,
        "threats": threats,
        "popup_threats": popups,
    }


def direct_distance_km(scene: dict[str, Any]) -> float:
    wps = scene["waypoints"]
    cell_km = scene["flight_profile"]["cell_size_m"] / 1000.0
    total = 0.0
    for i in range(1, len(wps)):
        total += math.hypot(wps[i]["x"] - wps[i - 1]["x"], wps[i]["y"] - wps[i - 1]["y"])
    return max(0.5, total * cell_km)


def evaluate_policy(
    rpc: RpcClient, scene: dict[str, Any], risk_weight: float, heuristic_weight: float
) -> dict[str, Any]:
    has_popups = len(scene.get("popup_threats", [])) > 0
    cmd = "simulate" if has_popups else "plan"
    cfg = {
        "algorithm": "astar",
        "heuristic": "octile",
        "movement": "8-way",
        "risk_weight": risk_weight,
        "heuristic_weight": heuristic_weight,
        "record_explored": False,
        "smooth": True,
        "compare": False,
    }
    res = rpc.call(cmd, {"scene": scene, "config": cfg})
    if res["status"] != "Found":
        return {
            "found": False,
            "score": -1000.0,
            "survive": 0.0,
            "fuel": 0.0,
            "detour": 10.0,
            "runtime_ms": res["runtime_us"] / 1000.0,
            "nodes": res["nodes_expanded"],
        }

    tele = res["telemetry"]
    survive = float(tele["survival_probability_pct"])
    fuel = float(tele["fuel_remaining_pct"])
    dist_km = float(tele["smoothed_distance_km"])
    direct_km = direct_distance_km(scene)
    detour_ratio = max(0.0, dist_km / direct_km - 1.0)
    runtime_ms = float(res["runtime_us"]) / 1000.0
    nodes = int(res["nodes_expanded"])

    # Mission utility score balancing survivability, fuel endurance, detour efficiency, and
    # real-time latency budget (prefers exact optimal w=1.0 when solve < 1.2ms, inflates w on large grids)
    low_survive_penalty = max(0.0, 95.0 - survive) * 1.15
    low_fuel_penalty = max(0.0, 20.0 - fuel) * 1.60
    compute_penalty = max(0.0, runtime_ms - 1.0) * 2.0 + max(0.0, nodes - 2000) * 0.0010

    score = (
        0.75 * survive
        + 0.22 * fuel
        - 10.0 * detour_ratio
        - low_survive_penalty
        - low_fuel_penalty
        - compute_penalty
    )
    return {
        "found": True,
        "score": score,
        "survive": survive,
        "fuel": fuel,
        "detour": detour_ratio,
        "runtime_ms": runtime_ms,
        "nodes": nodes,
    }


def build_basis(f: list[float]) -> list[float]:
    return [
        1.0,
        f[0],
        f[1],
        f[2],
        f[3],
        f[4],
        f[5],
        f[6],
        f[7],
        f[0] * f[1],
        f[1] * f[6],
        f[4] * f[5],
        f[7] * f[7],
    ]


def solve_linear_system(a: list[list[float]], b: list[float]) -> list[float]:
    """Gaussian elimination with partial pivoting (zero external dependencies)."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        m[col], m[pivot] = m[pivot], m[col]
        diag = m[col][col]
        if abs(diag) < 1e-12:
            continue
        inv = 1.0 / diag
        for j in range(col, n + 1):
            m[col][j] *= inv
        for r in range(n):
            if r != col:
                factor = m[r][col]
                if factor != 0.0:
                    for j in range(col, n + 1):
                        m[r][j] -= factor * m[col][j]
    return [m[i][n] for i in range(n)]


def fit_ridge(x_rows: list[list[float]], y: list[float], alpha: float) -> list[float]:
    d = len(x_rows[0])
    xtx = [[0.0] * d for _ in range(d)]
    xty = [0.0] * d
    for row, yi in zip(x_rows, y):
        for i in range(d):
            xty[i] += row[i] * yi
            ri = row[i]
            for j in range(d):
                xtx[i][j] += ri * row[j]
    # Regularize non-bias terms
    for i in range(1, d):
        xtx[i][i] += alpha
    return solve_linear_system(xtx, xty)


def predict_linear(beta: list[float], phi: list[float], lo: float, hi: float, step: float) -> float:
    val = sum(b * p for b, p in zip(beta, phi))
    clamped = max(lo, min(hi, val))
    return round(clamped / step) * step


def select_alpha_cv(x_rows: list[list[float]], y: list[float], candidates: list[float]) -> float:
    """5-fold cross-validation for Ridge L2 regularization strength."""
    n = len(x_rows)
    folds = 5
    best_alpha = candidates[0]
    best_mse = float("inf")
    for alpha in candidates:
        sq_err = 0.0
        for fold in range(folds):
            tr_x, tr_y, va_x, va_y = [], [], [], []
            for i in range(n):
                if i % folds == fold:
                    va_x.append(x_rows[i])
                    va_y.append(y[i])
                else:
                    tr_x.append(x_rows[i])
                    tr_y.append(y[i])
            beta = fit_ridge(tr_x, tr_y, alpha)
            for row, yt in zip(va_x, va_y):
                yp = sum(b * p for b, p in zip(beta, row))
                sq_err += (yp - yt) ** 2
        mse = sq_err / max(1, n)
        if mse < best_mse:
            best_mse = mse
            best_alpha = alpha
    return best_alpha


@dataclass
class ScenarioSample:
    name: str
    regime: str
    is_builtin: bool
    scene: dict[str, Any]
    features: list[float]
    basis: list[float]
    best_lambda: float
    best_w: float
    oracle_metrics: dict[str, Any]


def update_policy_header(
    beta_risk: list[float],
    beta_w: list[float],
    num_scenarios: int,
    num_rollouts: int,
    held_out_survive: float,
    baseline_survive: float,
) -> None:
    src = POLICY_HEADER.read_text(encoding="utf-8")
    risk_str = ", ".join(f"{v:.6f}" for v in beta_risk)
    w_str = ", ".join(f"{v:.6f}" for v in beta_w)
    block = (
        "// BEGIN_TRAINED_POLICY_WEIGHTS (auto-updated by scripts/train_tactical_policy.py)\n"
        f"  static constexpr int kTrainingScenarios = {num_scenarios};\n"
        f"  static constexpr int kTrainingRollouts = {num_rollouts};\n"
        f"  static constexpr double kHeldOutMeanSurvivePct = {held_out_survive:.2f};\n"
        f"  static constexpr double kHeldOutBaselineSurvivePct = {baseline_survive:.2f};\n\n"
        f"  static constexpr std::array<double, kBasisDim> kRiskWeightBeta = {{\n"
        f"      {risk_str},\n"
        f"  }};\n"
        f"  static constexpr std::array<double, kBasisDim> kHeuristicWeightBeta = {{\n"
        f"      {w_str},\n"
        f"  }};\n"
        "  // END_TRAINED_POLICY_WEIGHTS"
    )
    updated, count = re.subn(
        r"// BEGIN_TRAINED_POLICY_WEIGHTS.*?// END_TRAINED_POLICY_WEIGHTS",
        block,
        src,
        flags=re.DOTALL,
    )
    if count != 1:
        raise RuntimeError("Could not locate BEGIN/END_TRAINED_POLICY_WEIGHTS markers in header.")
    POLICY_HEADER.write_text(updated, encoding="utf-8")


def main() -> int:
    t0 = time.perf_counter()
    bin_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_BIN
    if not bin_path.exists():
        print(f"ERROR: C++20 binary not found at {bin_path}", file=sys.stderr)
        return 1

    rng = random.Random(2026)
    rpc = RpcClient(bin_path)

    # 1. Load all built-in scenarios (01..12)
    builtin_paths = sorted(glob.glob(str(REPO_ROOT / "scenarios" / "*.scenario")))
    all_entries: list[tuple[str, str, bool, dict[str, Any]]] = []
    for sp in builtin_paths:
        loaded = rpc.call("load_scenario", {"path": sp})
        sc = loaded["scenario"]
        regime = "popup_ambush" if sc.get("popup_threats") else "builtin_static"
        all_entries.append((Path(sp).name, regime, True, sc))

    # 2. Generate 138 diverse procedural scenarios across 6 combat regimes -> 150 total
    regimes = [
        ("alpine_stealth", 24),
        ("popup_ambush", 30),
        ("storm_tight_fuel", 24),
        ("urban_canyon", 22),
        ("dense_iads", 22),
        ("large_theater", 16),
    ]
    proc_idx = 1
    for regime, target_count in regimes:
        generated = 0
        attempts = 0
        while generated < target_count and attempts < target_count * 6:
            attempts += 1
            sc = make_procedural_scene(regime, rng, proc_idx)
            # Quick solvability verification at neutral policy
            probe = evaluate_policy(rpc, sc, 6.0, 1.0)
            if probe["found"]:
                all_entries.append((sc["name"], regime, False, sc))
                generated += 1
                proc_idx += 1

    print(
        f"[train] Prepared {len(all_entries)} valid tactical scenarios "
        f"({len(builtin_paths)} built-in + {len(all_entries) - len(builtin_paths)} procedural)."
    )

    # 3. Extract bit-exact C++20 features & find oracle-optimal (λ*, w*) across 15 policies each
    samples: list[ScenarioSample] = []
    total_rollouts = 0
    for name, regime, is_builtin, sc in all_entries:
        rec = rpc.call("recommend_policy", {"scene": sc})
        feats = [float(v) for v in rec["features"]]
        basis = build_basis(feats)

        best_score = -1e18
        best_pair = (6.0, 1.0)
        best_metrics: dict[str, Any] = {}
        scored_candidates: list[tuple[float, float, float, dict[str, Any]]] = []
        for lam, w_inf in CANDIDATE_POLICIES:
            m = evaluate_policy(rpc, sc, lam, w_inf)
            total_rollouts += 1
            if m["found"]:
                scored_candidates.append((m["score"], lam, w_inf, m))
                if m["score"] > best_score:
                    best_score = m["score"]
                    best_pair = (lam, w_inf)
                    best_metrics = m

        if scored_candidates:
            # Softmax-weighted target over near-optimal policies (eliminates tie-breaking bias)
            weights = [math.exp(max(-20.0, (sc_val - best_score) / 0.6)) for sc_val, _, _, _ in scored_candidates]
            w_sum = sum(weights)
            target_lam = sum(wt * lam for wt, (_, lam, _, _) in zip(weights, scored_candidates)) / w_sum
            target_w = sum(wt * w_i for wt, (_, _, w_i, _) in zip(weights, scored_candidates)) / w_sum
            samples.append(
                ScenarioSample(
                    name=name,
                    regime=regime,
                    is_builtin=is_builtin,
                    scene=sc,
                    features=feats,
                    basis=basis,
                    best_lambda=target_lam,
                    best_w=target_w,
                    oracle_metrics=best_metrics,
                )
            )

    # 4. Deterministic 80/20 Train / Held-Out Test split (stratified: keep 30 unseen procedural scenarios in test)
    proc_samples = [s for s in samples if not s.is_builtin]
    builtin_samples = [s for s in samples if s.is_builtin]
    rng.shuffle(proc_samples)
    test_set = proc_samples[:30]
    train_set = builtin_samples + proc_samples[30:]

    x_train = [s.basis for s in train_set]
    y_risk = [s.best_lambda for s in train_set]
    y_w = [s.best_w for s in train_set]

    alphas = [0.05, 0.2, 0.5, 1.0, 2.5, 5.0, 10.0, 20.0]
    best_alpha_risk = select_alpha_cv(x_train, y_risk, alphas)
    best_alpha_w = select_alpha_cv(x_train, y_w, alphas)

    beta_risk = fit_ridge(x_train, y_risk, best_alpha_risk)
    beta_w = fit_ridge(x_train, y_w, best_alpha_w)

    # 5. Evaluate trained model vs. baselines on Held-Out Test Set (30 unseen scenarios)
    def eval_suite(
        suite: list[ScenarioSample], label: str
    ) -> dict[str, dict[str, float]]:
        policies: dict[str, Any] = {
            "Naive Shortest (λ=0.0, w=1.0)": lambda _s: (0.0, 1.0),
            "Fixed Static (λ=4.0, w=1.0)": lambda _s: (4.0, 1.0),
            "Fixed High-Stealth (λ=12.0, w=1.0)": lambda _s: (12.0, 1.0),
            "Trained Policy Model (C++20)": lambda s: (
                predict_linear(beta_risk, s.basis, 1.5, 15.0, 0.5),
                predict_linear(beta_w, s.basis, 1.0, 1.6, 0.05),
            ),
            "Oracle Upper Bound": lambda s: (s.best_lambda, s.best_w),
        }
        out: dict[str, dict[str, float]] = {}
        for pname, fn in policies.items():
            scores, survives, fuels, detours, times_ms, nodes_list = [], [], [], [], [], []
            for s in suite:
                lam, w_inf = fn(s)
                m = evaluate_policy(rpc, s.scene, lam, w_inf)
                scores.append(m["score"])
                survives.append(m["survive"])
                fuels.append(m["fuel"])
                detours.append(m["detour"] * 100.0)
                times_ms.append(m["runtime_ms"])
                nodes_list.append(m["nodes"])
            n = max(1, len(suite))
            out[pname] = {
                "mean_score": sum(scores) / n,
                "mean_survive_pct": sum(survives) / n,
                "mean_fuel_pct": sum(fuels) / n,
                "mean_detour_pct": sum(detours) / n,
                "mean_runtime_ms": sum(times_ms) / n,
                "mean_nodes": sum(nodes_list) / n,
            }
        print(f"\n=== Evaluation: {label} (N={len(suite)}) ===")
        for pname, stats in out.items():
            print(
                f"  {pname:36s} | Score={stats['mean_score']:6.2f} | "
                f"Survive={stats['mean_survive_pct']:5.1f}% | Fuel={stats['mean_fuel_pct']:5.1f}% | "
                f"Detour={stats['mean_detour_pct']:5.1f}% | Time={stats['mean_runtime_ms']:5.2f}ms"
            )
        return out

    held_out_eval = eval_suite(test_set, "Held-Out Unseen Test Scenarios")
    builtin_eval = eval_suite(builtin_samples, "12 Built-In Showcase Scenarios")

    # Per-builtin scenario predictions table
    builtin_rows: list[dict[str, Any]] = []
    for s in builtin_samples:
        pred_lam = predict_linear(beta_risk, s.basis, 1.5, 15.0, 0.5)
        pred_w = predict_linear(beta_w, s.basis, 1.0, 1.6, 0.05)
        m_pred = evaluate_policy(rpc, s.scene, pred_lam, pred_w)
        m_base = evaluate_policy(rpc, s.scene, 4.0, 1.0)
        builtin_rows.append(
            {
                "file": s.name,
                "pred_lambda": pred_lam,
                "pred_w": pred_w,
                "survive_pct": m_pred["survive"],
                "baseline_survive_pct": m_base["survive"],
                "fuel_pct": m_pred["fuel"],
                "runtime_ms": m_pred["runtime_ms"],
                "score": m_pred["score"],
            }
        )

    rpc.close()

    # 6. Export trained weights straight into C++20 header
    held_model_survive = held_out_eval["Trained Policy Model (C++20)"]["mean_survive_pct"]
    held_base_survive = held_out_eval["Fixed Static (λ=4.0, w=1.0)"]["mean_survive_pct"]
    update_policy_header(
        beta_risk=beta_risk,
        beta_w=beta_w,
        num_scenarios=len(samples),
        num_rollouts=total_rollouts,
        held_out_survive=held_model_survive,
        baseline_survive=held_base_survive,
    )

    elapsed = time.perf_counter() - t0

    # 7. Write JSON artifact & Markdown report
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(
        json.dumps(
            {
                "total_scenarios": len(samples),
                "train_scenarios": len(train_set),
                "held_out_scenarios": len(test_set),
                "total_cpp20_rollouts": total_rollouts,
                "ridge_alpha_risk": best_alpha_risk,
                "ridge_alpha_w": best_alpha_w,
                "beta_risk": beta_risk,
                "beta_w": beta_w,
                "held_out_eval": held_out_eval,
                "builtin_eval": builtin_eval,
                "builtin_predictions": builtin_rows,
                "wall_time_sec": round(elapsed, 2),
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    lines = [
        "# Tactical Policy Model Training & Held-Out Evaluation Report",
        "",
        f"> **Trained over `{len(samples)}` multi-regime tactical scenarios (`{len(train_set)}` train / `{len(test_set)}` unseen held-out test) via `{total_rollouts}` native C++20 solver/simulator rollouts in `{elapsed:.2f} s`.**",
        "",
        "## 1. Model Architecture & Zero Train/Serve Skew",
        "- **Feature Extractor (`TacticalPolicyModel::extract_features`):** 8 physical environment features extracted natively in C++20 (`< 0.05 ms`): `threat_density`, `corridor_threat`, `peak_threat`, `obstacle_density`, `wind_ratio`, `fuel_tightness`, `popup_intensity`, `map_scale`.",
        "- **Basis Expansion (`13D`):** Linear + physical interaction terms (`threat_density × corridor_threat`, `corridor_threat × popup_intensity`, `wind_ratio × fuel_tightness`, `map_scale²`).",
        f"- **Optimization:** 5-fold Cross-Validated Ridge Regression (`α_λ = {best_alpha_risk}`, `α_w = {best_alpha_w}`) predicting mission-optimal `(λ, w)` directly embedded as `constexpr` weights in `include/uav_planner/core/tactical_policy_model.hpp`.",
        "",
        "## 2. Held-Out Test Set Benchmark (30 Unseen Scenarios Across 6 Regimes)",
        "",
        "| Policy | Mean Utility Score | Mean P(Survive) | Mean Fuel Rem. | Mean Detour | Mean C++20 Solve |",
        "| :--- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for pname, st in held_out_eval.items():
        bold = "**" if "Trained Policy" in pname else ""
        lines.append(
            f"| {bold}{pname}{bold} | {bold}{st['mean_score']:.2f}{bold} | "
            f"{bold}{st['mean_survive_pct']:.1f}%{bold} | {st['mean_fuel_pct']:.1f}% | "
            f"+{st['mean_detour_pct']:.1f}% | {st['mean_runtime_ms']:.2f} ms |"
        )

    lines += [
        "",
        "## 3. Built-In 12 Tactical Scenarios — Trained Policy Predictions",
        "",
        "| Scenario | Pred. λ | Pred. w | Model P(Survive) | Static (λ=4) P(Survive) | Fuel Rem. | C++20 Time |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in builtin_rows:
        lines.append(
            f"| `{row['file']}` | `{row['pred_lambda']:.1f}` | `{row['pred_w']:.2f}` | "
            f"**{row['survive_pct']:.1f}%** | {row['baseline_survive_pct']:.1f}% | "
            f"{row['fuel_pct']:.1f}% | {row['runtime_ms']:.2f} ms |"
        )

    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"\n[train] Updated C++20 header -> {POLICY_HEADER}")
    print(f"[train] Wrote training report -> {REPORT_PATH}")
    print(f"[train] Completed {total_rollouts} native C++20 rollouts in {elapsed:.2f}s.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
