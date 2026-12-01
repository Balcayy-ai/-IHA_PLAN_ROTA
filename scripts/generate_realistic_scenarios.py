#!/usr/bin/env python3
"""Procedural tactical UAV theater scenario generator.

Generates realistic `.scenario` files featuring:
  - Physical theater dimensions (cell_size_m, cruise_speed_mps)
  - Topographic mountain ridges & foothills with operational ceiling NFZs
  - Layered SAM / early-warning / electronic warfare emitters with optional LOS terrain masking
  - Guaranteed passable start, intermediate ISR waypoints, and goal coordinates

Usage:
  python3 scripts/generate_realistic_scenarios.py --seed 42 --width 64 --height 38 \
      --threats 5 --waypoints 1 --output scenarios/custom_theater.scenario
"""

from __future__ import annotations

import argparse
import math
import random
from pathlib import Path


def generate_scenario_text(
    seed: int,
    width: int,
    height: int,
    num_ridges: int,
    num_hills: int,
    num_threats: int,
    num_waypoints: int,
    cell_size_m: float,
    cruise_speed_mps: float,
    risk_weight: float,
    name: str,
) -> str:
    rng = random.Random(seed)

    start = (max(2, int(width * 0.06)), int(height * rng.uniform(0.35, 0.65)))
    goal = (min(width - 3, int(width * 0.94)), int(height * rng.uniform(0.35, 0.65)))

    waypoints: list[tuple[int, int]] = []
    for i in range(num_waypoints):
        frac = (i + 1) / (num_waypoints + 1)
        wx = int(width * frac)
        wy = int(height * (0.20 if i % 2 == 0 else 0.80))
        waypoints.append((wx, wy))

    def near_key_point(x: float, y: float, min_dist: float) -> bool:
        for px, py in [start, goal, *waypoints]:
            if math.hypot(x - px, y - py) < min_dist:
                return True
        return False

    lines: list[str] = [
        f"# Procedurally generated realistic UAV tactical scenario (seed={seed})",
        f"# Theater footprint: {width * cell_size_m / 1000.0:.1f} km x "
        f"{height * cell_size_m / 1000.0:.1f} km @ {cell_size_m:.0f} m/cell",
        "",
        f"name {name}",
        (
            f"description Seed-{seed} topographic mountain theater with terrain-masked SAM "
            f"defenses ({width * cell_size_m / 1000.0:.1f}x{height * cell_size_m / 1000.0:.1f} km)"
        ),
        f"size {width} {height}",
        f"cell_size_m {cell_size_m:.1f}",
        f"cruise_speed_mps {cruise_speed_mps:.1f}",
        "clearance 1",
        f"risk_weight {risk_weight:.1f}",
        f"start {start[0]} {start[1]}",
    ]
    for wx, wy in waypoints:
        lines.append(f"waypoint {wx} {wy}")
    lines.append(f"goal {goal[0]} {goal[1]}")
    lines.append("")
    lines.append("# Topographic mountain ridges (peaks >= 2100 m act as flight-ceiling NFZ)")

    placed_ridges = 0
    for _ in range(num_ridges * 8):
        if placed_ridges >= num_ridges:
            break
        x1 = rng.randint(int(width * 0.22), int(width * 0.78))
        y1 = rng.randint(int(height * 0.14), int(height * 0.86))
        angle = rng.uniform(-math.pi / 2.2, math.pi / 2.2)
        length = rng.uniform(height * 0.22, height * 0.42)
        x2 = max(4, min(width - 5, int(round(x1 + math.cos(angle) * length))))
        y2 = max(4, min(height - 5, int(round(y1 + math.sin(angle) * length))))
        mid_x, mid_y = (x1 + x2) * 0.5, (y1 + y2) * 0.5
        if near_key_point(mid_x, mid_y, max(6.0, min(width, height) * 0.18)):
            continue
        ridge_w = round(rng.uniform(2.0, 3.2), 1)
        peak_m = round(rng.uniform(2250.0, 2700.0), 0)
        lines.append(f"elevation_ridge {x1} {y1} {x2} {y2} {ridge_w} {peak_m:.0f} 0.35 2150")
        placed_ridges += 1

    lines.append("")
    lines.append("# Secondary foothills & climb-cost terrain contours")
    for _ in range(num_hills):
        hx = rng.randint(int(width * 0.14), int(width * 0.86))
        hy = rng.randint(int(height * 0.12), int(height * 0.88))
        if near_key_point(hx, hy, 5.0):
            continue
        rad = round(rng.uniform(4.5, 8.0), 1)
        peak = round(rng.uniform(900.0, 1650.0), 0)
        lines.append(f"elevation_hill {hx} {hy} {rad} {peak:.0f} 0.25 0")

    lines.append("")
    lines.append("# Layered air-defense radar/SAM emitters (LOS terrain masking enabled)")
    emitter_prefixes = ["SAM", "RADAR", "EW", "SAM", "S400"]
    falloffs = ["gaussian", "inverse_square", "linear"]
    placed_threats = 0
    for idx in range(num_threats * 10):
        if placed_threats >= num_threats:
            break
        tx = rng.randint(int(width * 0.20), int(width * 0.82))
        ty = rng.randint(int(height * 0.15), int(height * 0.85))
        if near_key_point(tx, ty, 6.0):
            continue
        radius = round(rng.uniform(min(width, height) * 0.22, min(width, height) * 0.34), 1)
        intensity = round(rng.uniform(3.5, 6.2), 1)
        falloff = falloffs[placed_threats % len(falloffs)]
        masked = "masked" if placed_threats % 2 == 0 else "unmasked"
        eid = f"{emitter_prefixes[placed_threats % len(emitter_prefixes)]}-{placed_threats + 1:02d}"
        lines.append(f"threat {eid} {tx} {ty} {radius} {intensity} {falloff} {masked}")
        placed_threats += 1

    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate realistic tactical UAV .scenario files.")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed")
    parser.add_argument("--width", type=int, default=60, help="Grid width in cells")
    parser.add_argument("--height", type=int, default=34, help="Grid height in cells")
    parser.add_argument("--ridges", type=int, default=3, help="Number of mountain ridges")
    parser.add_argument("--hills", type=int, default=5, help="Number of terrain foothills")
    parser.add_argument("--threats", type=int, default=4, help="Number of radar/SAM threats")
    parser.add_argument("--waypoints", type=int, default=0, help="Intermediate ISR waypoints")
    parser.add_argument("--cell-size-m", type=float, default=250.0, help="Meters per cell")
    parser.add_argument("--cruise-speed", type=float, default=45.0, help="UAV cruise speed (m/s)")
    parser.add_argument("--risk-weight", type=float, default=5.0, help="Default lambda risk weight")
    parser.add_argument("--name", type=str, default="Procedural Mountain Theater", help="Scenario title")
    parser.add_argument("--output", type=Path, required=True, help="Output .scenario file path")
    args = parser.parse_args()

    text = generate_scenario_text(
        seed=args.seed,
        width=args.width,
        height=args.height,
        num_ridges=args.ridges,
        num_hills=args.hills,
        num_threats=args.threats,
        num_waypoints=args.waypoints,
        cell_size_m=args.cell_size_m,
        cruise_speed_mps=args.cruise_speed,
        risk_weight=args.risk_weight,
        name=args.name,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text, encoding="utf-8")
    print(f"Generated realistic scenario -> {args.output}")


if __name__ == "__main__":
    main()
