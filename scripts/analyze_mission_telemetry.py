#!/usr/bin/env python3
"""Telemetry & Big-O scaling analyzer + publication-grade SVG chart generator.

Invokes the compiled C++20 `uav_planner_cli` binary to collect:
  1. Pareto trade-off sweep (Distance km vs Survivability P_survive %) across lambda values.
  2. Multi-scale Big-O benchmark (25x25 to 500x500) comparing Dijkstra, A* (Octile), and Weighted A*.

Outputs a zero-dependency, dark-tactical vector chart SVG suitable for README/reports.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path
from xml.sax.saxutils import escape


def run_cmd(cmd: list[str]) -> str:
    proc = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return proc.stdout


def collect_pareto_points(cli: Path, scenario: Path, lambdas: list[float]) -> list[dict]:
    points: list[dict] = []
    with tempfile.TemporaryDirectory() as tmpdir:
        for lam in lambdas:
            out_json = Path(tmpdir) / f"lam_{lam:.2f}.json"
            run_cmd(
                [
                    str(cli),
                    "--scenario",
                    str(scenario),
                    "--algo",
                    "astar",
                    "--heuristic",
                    "octile",
                    "--risk-weight",
                    str(lam),
                    "--smooth",
                    "--no-color",
                    "--export-json",
                    str(out_json),
                ]
            )
            data = json.loads(out_json.read_text(encoding="utf-8"))
            tele = data.get("telemetry", {})
            points.append(
                {
                    "lambda": lam,
                    "distance_km": float(tele.get("smoothed_distance_km", 0.0)),
                    "survive_pct": float(tele.get("survival_probability_pct", 100.0)),
                    "risk": float(data["summary"]["cumulative_risk"]),
                    "ete": tele.get("ete", "00:00"),
                }
            )
    return points


def collect_benchmark_rows(cli: Path) -> list[dict]:
    output = run_cmd([str(cli), "--benchmark"])
    rows: list[dict] = []
    pattern = re.compile(
        r"^(\d+x\d+)\s+(\d+)\s+([0-9.]+)\s+(\d+)\s+([0-9.]+)\s+([0-9.]+)%\s+(\d+)\s+([0-9.]+)\s+([0-9.]+)"
    )
    for line in output.splitlines():
        m = pattern.match(line.strip())
        if m:
            n = int(m.group(1).split("x")[0])
            rows.append(
                {
                    "label": m.group(1),
                    "cells": n * n,
                    "dijk_exp": int(m.group(2)),
                    "dijk_ms": float(m.group(3)),
                    "astar_exp": int(m.group(4)),
                    "astar_ms": float(m.group(5)),
                    "reduction_pct": float(m.group(6)),
                    "wa_exp": int(m.group(7)),
                    "wa_ms": float(m.group(8)),
                    "wa_ratio": float(m.group(9)),
                }
            )
    return rows


def render_dual_chart_svg(pareto: list[dict], bench: list[dict]) -> str:
    w, h = 1140, 444
    font_sans = "Inter, -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif"
    font_mono = "'Geist Mono', 'JetBrains Mono', ui-monospace, SFMono-Regular, monospace"

    parts: list[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        "  <defs>",
        '    <linearGradient id="areaFade" x1="0" y1="0" x2="0" y2="1">',
        '      <stop offset="0%" stop-color="#10b981" stop-opacity="0.18"/>',
        '      <stop offset="100%" stop-color="#10b981" stop-opacity="0.0"/>',
        "    </linearGradient>",
        "  </defs>",
        '  <rect width="100%" height="100%" fill="#09090b"/>',
        # Clean Linear/Geist header
        f'  <text x="24" y="31" fill="#fafafa" font-family="{font_sans}" font-size="15.5" '
        'font-weight="600" letter-spacing="-0.2">Survivability Pareto Frontier &amp; Big-O Scaling</text>',
        f'  <text x="{w - 24}" y="31" text-anchor="end" fill="#71717a" font-family="{font_mono}" '
        'font-size="10.5">C++20 Release -O3  ·  25×25 → 500×500 (250k cells)</text>',
        f'  <line x1="24" y1="44" x2="{w - 24}" y2="44" stroke="#27272a" stroke-width="1"/>',
    ]

    # ---------- LEFT PANEL: PARETO FRONTIER ----------
    lx, ly, lw, lh = 24, 60, 534, 360
    parts.append(
        f'  <rect x="{lx}" y="{ly}" width="{lw}" height="{lh}" rx="3" fill="#111113" '
        'stroke="#27272a" stroke-width="1"/>'
    )
    parts.append(
        f'  <text x="{lx + 20}" y="{ly + 26}" fill="#fafafa" font-family="{font_sans}" '
        'font-size="13" font-weight="600">Distance vs Survivability Pareto Curve</text>'
    )
    parts.append(
        f'  <text x="{lx + 20}" y="{ly + 43}" fill="#71717a" font-family="{font_mono}" '
        'font-size="10">Sweeping threat penalty λ ∈ [0.0, 15.0] on Mountain Valley Corridor</text>'
    )
    parts.append(
        f'  <line x1="{lx}" y1="{ly + 54}" x2="{lx + lw}" y2="{ly + 54}" stroke="#27272a" stroke-width="1"/>'
    )

    px0, py0, pw, ph = lx + 62, ly + 76, lw - 96, lh - 134
    dists = [p["distance_km"] for p in pareto]
    d_min = min(dists) - 0.45
    d_max = max(dists) + 0.55

    def map_px(dist: float) -> float:
        return px0 + ((dist - d_min) / max(1e-6, d_max - d_min)) * pw

    def map_py(surv: float) -> float:
        return py0 + ph - (surv / 100.0) * ph

    for pct in [0, 25, 50, 75, 100]:
        gy = map_py(float(pct))
        dash = "" if pct == 0 else ' stroke-dasharray="3 3"'
        parts.append(
            f'  <line x1="{px0}" y1="{gy:.1f}" x2="{px0 + pw}" y2="{gy:.1f}" '
            f'stroke="#27272a" stroke-width="1"{dash}/>'
        )
        parts.append(
            f'  <text x="{px0 - 10}" y="{gy + 3.5:.1f}" text-anchor="end" fill="#71717a" '
            f'font-family="{font_mono}" font-size="9.5">{pct}%</text>'
        )

    for k in range(5):
        val = d_min + (d_max - d_min) * (k / 4.0)
        gx = map_px(val)
        parts.append(
            f'  <text x="{gx:.1f}" y="{py0 + ph + 18}" text-anchor="middle" fill="#71717a" '
            f'font-family="{font_mono}" font-size="9.5">{val:.1f} km</text>'
        )

    parts.append(
        f'  <text x="{px0 + pw / 2:.1f}" y="{py0 + ph + 38}" text-anchor="middle" fill="#a1a1aa" '
        f'font-family="{font_mono}" font-size="9.5">Smoothed Flight Distance (km)</text>'
    )

    # Smooth area fade + crisp 2px curve (Geist chart style, zero glow)
    coords = [(map_px(p["distance_km"]), map_py(p["survive_pct"])) for p in pareto]
    line_pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in coords)
    area_d = (
        f"M {coords[0][0]:.1f},{py0 + ph:.1f} "
        + " ".join(f"L {x:.1f},{y:.1f}" for x, y in coords)
        + f" L {coords[-1][0]:.1f},{py0 + ph:.1f} Z"
    )
    parts.append(f'  <path d="{area_d}" fill="url(#areaFade)"/>')
    parts.append(
        f'  <polyline points="{line_pts}" fill="none" stroke="#10b981" stroke-width="2.0" '
        'stroke-linecap="round" stroke-linejoin="round"/>'
    )

    visible_pts: list[tuple[dict, float, float]] = []
    for p in pareto:
        cx, cy = map_px(p["distance_km"]), map_py(p["survive_pct"])
        if visible_pts and math.hypot(cx - visible_pts[-1][1], cy - visible_pts[-1][2]) < 15.0:
            continue
        visible_pts.append((p, cx, cy))

    for idx, (p, cx, cy) in enumerate(visible_pts):
        stroke_col = (
            "#ef4444"
            if p["survive_pct"] < 60
            else ("#f59e0b" if p["survive_pct"] < 85 else "#10b981")
        )
        parts.append(
            f'  <circle cx="{cx:.1f}" cy="{cy:.1f}" r="4.2" fill="#09090b" '
            f'stroke="{stroke_col}" stroke-width="2.0"/>'
        )
        if idx == 0:
            dx, dy, anchor = 10.0, 3.5, "start"
        elif idx == len(visible_pts) - 1:
            dx, dy, anchor = 10.0, 4.0, "start"
        else:
            dx, dy, anchor = -10.0, -7.0, "end"
        lbl = f"λ={p['lambda']:g} · {p['survive_pct']:.1f}%"
        parts.append(
            f'  <text x="{cx + dx:.1f}" y="{cy + dy:.1f}" text-anchor="{anchor}" fill="#e4e4e7" '
            f'font-family="{font_mono}" font-size="9.2" font-weight="500">{escape(lbl)}</text>'
        )

    # ---------- RIGHT PANEL: BIG-O SCALING ----------
    rx, ry, rw, rh = 574, 60, 542, 360
    parts.append(
        f'  <rect x="{rx}" y="{ry}" width="{rw}" height="{rh}" rx="3" fill="#111113" '
        'stroke="#27272a" stroke-width="1"/>'
    )
    parts.append(
        f'  <text x="{rx + 20}" y="{ry + 26}" fill="#fafafa" font-family="{font_sans}" '
        'font-size="13" font-weight="600">Multi-Scale Runtime — O(|V| log |V|)</text>'
    )
    if bench:
        last = bench[-1]
        parts.append(
            f'  <text x="{rx + 20}" y="{ry + 43}" fill="#a1a1aa" font-family="{font_mono}" '
            f'font-size="10">@ {last["label"]}: A* {last["astar_ms"]:.2f} ms vs '
            f'Dijkstra {last["dijk_ms"]:.2f} ms  (-{last["reduction_pct"]:.1f}% expanded nodes)</text>'
        )
    parts.append(
        f'  <line x1="{rx}" y1="{ry + 54}" x2="{rx + rw}" y2="{ry + 54}" stroke="#27272a" stroke-width="1"/>'
    )

    bx0, by0, bw, bh = rx + 58, ry + 76, rw - 82, rh - 140
    max_ms = max((r["dijk_ms"] for r in bench), default=10.0)
    y_ceil = math.ceil(max_ms / 10.0) * 10.0

    for k in range(5):
        val = y_ceil * (k / 4.0)
        gy = by0 + bh - (val / max(1e-6, y_ceil)) * bh
        dash = "" if k == 0 else ' stroke-dasharray="3 3"'
        parts.append(
            f'  <line x1="{bx0}" y1="{gy:.1f}" x2="{bx0 + bw}" y2="{gy:.1f}" '
            f'stroke="#27272a" stroke-width="1"{dash}/>'
        )
        parts.append(
            f'  <text x="{bx0 - 8}" y="{gy + 3.5:.1f}" text-anchor="end" fill="#71717a" '
            f'font-family="{font_mono}" font-size="9.5">{val:.0f}ms</text>'
        )

    group_w = bw / max(1, len(bench))
    bar_w = min(20.0, group_w * 0.24)
    # Disciplined Geist/Blueprint bar series: muted zinc baseline, white optimal A*, Blueprint blue WA*
    series = [
        ("dijk_ms", "#52525b", "Dijkstra (Baseline)"),
        ("astar_ms", "#fafafa", "A* Octile (Optimal)"),
        ("wa_ms", "#3b82f6", "Weighted A* (w=1.5)"),
    ]

    for idx, row in enumerate(bench):
        gx_center = bx0 + (idx + 0.5) * group_w
        for s_idx, (key, color, _) in enumerate(series):
            val = float(row[key])
            bar_h = max(2.0, (val / max(1e-6, y_ceil)) * bh)
            x_bar = gx_center + (s_idx - 1) * (bar_w + 3.0) - bar_w / 2.0
            y_bar = by0 + bh - bar_h
            parts.append(
                f'  <rect x="{x_bar:.1f}" y="{y_bar:.1f}" width="{bar_w:.1f}" height="{bar_h:.1f}" '
                f'rx="1.5" fill="{color}"/>'
            )
            if idx >= len(bench) - 3:
                parts.append(
                    f'  <text x="{x_bar + bar_w / 2:.1f}" y="{y_bar - 5:.1f}" text-anchor="middle" '
                    f'fill="#a1a1aa" font-family="{font_mono}" font-size="8.2">{val:.1f}</text>'
                )
        parts.append(
            f'  <text x="{gx_center:.1f}" y="{by0 + bh + 18}" text-anchor="middle" fill="#a1a1aa" '
            f'font-family="{font_mono}" font-size="9.5">{row["label"]}</text>'
        )

    leg_y = by0 + bh + 44
    for s_idx, (_, color, label) in enumerate(series):
        lx_item = bx0 + s_idx * 156
        parts.append(
            f'  <rect x="{lx_item}" y="{leg_y - 8}" width="9" height="9" rx="1" fill="{color}"/>'
        )
        parts.append(
            f'  <text x="{lx_item + 14}" y="{leg_y}" fill="#a1a1aa" font-family="{font_mono}" '
            f'font-size="9.2">{escape(label)}</text>'
        )

    parts.append("</svg>")
    return "\n".join(parts) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze UAV planner telemetry and render SVG chart.")
    parser.add_argument("--cli", type=Path, default=Path("build/release/uav_planner_cli"))
    parser.add_argument("--scenario", type=Path, default=Path("scenarios/01_corridor_radar.scenario"))
    parser.add_argument(
        "--output-svg", type=Path, default=Path("docs/assets/performance_and_pareto_chart.svg")
    )
    args = parser.parse_args()

    lambdas = [0.0, 0.5, 1.0, 2.0, 4.0, 8.0, 15.0]
    pareto = collect_pareto_points(args.cli, args.scenario, lambdas)
    bench = collect_benchmark_rows(args.cli)

    svg = render_dual_chart_svg(pareto, bench)
    args.output_svg.parent.mkdir(parents=True, exist_ok=True)
    args.output_svg.write_text(svg, encoding="utf-8")

    print(f"Exported Pareto & Big-O analytics SVG -> {args.output_svg}")
    print("\n--- Pareto Sweep Summary ---")
    for p in pareto:
        print(
            f"  lambda={p['lambda']:<5.1f} | dist={p['distance_km']:5.2f} km | "
            f"ETE={p['ete']} | risk={p['risk']:6.2f} | P(survive)={p['survive_pct']:5.1f}%"
        )


if __name__ == "__main__":
    main()
