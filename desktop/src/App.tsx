import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Cpu,
  Crosshair,
  Download,
  Flag,
  Layers,
  MapPin,
  Pause,
  Play,
  Radar,
  RotateCcw,
  ShieldAlert,
  Trash2,
  Wind,
} from 'lucide-react';

import { TacticalCanvas, type EditTool } from './components/TacticalCanvas';
import type {
  GridPos,
  PingResponse,
  PlanResponse,
  RunConfig,
  ScenarioListItem,
  SceneSpec,
  SimulateResponse,
  StepTelemetry,
} from './types/engine';

type WorkspaceMode = 'plan' | 'compare' | 'simulate';

const DEFAULT_CONFIG: RunConfig = {
  algorithm: 'astar',
  heuristic: 'octile',
  movement: '8-way',
  risk_weight: 5.0,
  heuristic_weight: 1.0,
  record_explored: false,
  smooth: true,
  compare: false,
};

function formatClock(totalSeconds: number): string {
  const sec = Math.max(0, Math.round(totalSeconds));
  const mins = Math.floor(sec / 60);
  const rem = sec % 60;
  return `${String(mins).padStart(2, '0')}:${String(rem).padStart(2, '0')}`;
}

function sampleStepTelemetry(
  steps: StepTelemetry[] | undefined,
  progress: number
): StepTelemetry | null {
  if (!steps || steps.length === 0) return null;
  if (steps.length === 1) return steps[0];
  const clamped = Math.max(0, Math.min(1, progress));
  const idxFloat = clamped * (steps.length - 1);
  const i0 = Math.min(steps.length - 2, Math.floor(idxFloat));
  const u = idxFloat - i0;
  const a = steps[i0];
  const b = steps[i0 + 1];
  return {
    d: a.d + u * (b.d - a.d),
    t: a.t + u * (b.t - a.t),
    f: a.f + u * (b.f - a.f),
    s: a.s + u * (b.s - a.s),
    r: a.r + u * (b.r - a.r),
  };
}

function computeClosestPathRatio(path: GridPos[], target: GridPos): number {
  if (path.length < 2) return 0.3;
  let bestIdx = 0;
  let bestDistSq = Number.POSITIVE_INFINITY;
  for (let i = 0; i < path.length; i += 1) {
    const dx = path[i].x - target.x;
    const dy = path[i].y - target.y;
    const d2 = dx * dx + dy * dy;
    if (d2 < bestDistSq) {
      bestDistSq = d2;
      bestIdx = i;
    }
  }
  return bestIdx / (path.length - 1);
}

export const App: React.FC = () => {
  const [engineInfo, setEngineInfo] = useState<PingResponse | null>(null);
  const [scenarios, setScenarios] = useState<ScenarioListItem[]>([]);
  const [selectedScenarioPath, setSelectedScenarioPath] = useState<string>('');
  const [scene, setScene] = useState<SceneSpec | null>(null);
  const [config, setConfig] = useState<RunConfig>(DEFAULT_CONFIG);
  const [mode, setMode] = useState<WorkspaceMode>('plan');
  const [activeTool, setActiveTool] = useState<EditTool>('inspect');
  const [isSceneCustomized, setIsSceneCustomized] = useState<boolean>(false);

  const [planResult, setPlanResult] = useState<PlanResponse | null>(null);
  const [simResult, setSimResult] = useState<SimulateResponse | null>(null);
  const [errorMsg, setErrorMsg] = useState<string | null>(null);
  const [exportNotice, setExportNotice] = useState<string | null>(null);

  const [isPlaying, setIsPlaying] = useState<boolean>(false);
  const [hasLaunched, setHasLaunched] = useState<boolean>(false);
  const [playback, setPlayback] = useState<number>(0.48);
  const [sweepAngle, setSweepAngle] = useState<number>(0);
  const scrubberRef = useRef<HTMLDivElement | null>(null);

  // Boot native C++20 sidecar engine & list built-in scenarios
  useEffect(() => {
    const api = window.uavEngine;
    if (!api) {
      setErrorMsg('Desktop IPC bridge unavailable. Launch via Electron (npm start).');
      return;
    }

    let cancelled = false;
    const init = async (): Promise<void> => {
      try {
        const ping = await api.ping();
        const listed = await api.listScenarios();
        if (cancelled) return;
        setEngineInfo(ping);
        setScenarios(listed.scenarios);
        const preferred =
          listed.scenarios.find((s) => s.file.includes('05_terrain')) ?? listed.scenarios[0];
        if (preferred) {
          setSelectedScenarioPath(preferred.path);
          const loaded = await api.loadScenario(preferred.path);
          if (cancelled) return;
          setScene(loaded.scenario);
          setConfig((prev) => ({ ...prev, risk_weight: loaded.scenario.default_risk_weight }));
        }
      } catch (err: unknown) {
        if (!cancelled) {
          setErrorMsg(err instanceof Error ? err.message : String(err));
        }
      }
    };
    void init();
    return () => {
      cancelled = true;
    };
  }, []);

  // Re-run native C++20 planner / simulator whenever scene, config, or mode changes
  useEffect(() => {
    const api = window.uavEngine;
    if (!api || !scene) return;

    let cancelled = false;
    const run = async (): Promise<void> => {
      try {
        setErrorMsg(null);
        const effectiveConfig: RunConfig = {
          ...config,
          compare: mode === 'compare',
          record_explored: config.record_explored || mode === 'compare',
        };
        if (mode === 'simulate') {
          const res = await api.simulate(scene, effectiveConfig);
          if (!cancelled) {
            setSimResult(res);
            if (res.status !== 'Found') {
              setErrorMsg(`No valid route (${res.status}) — adjust NFZ or Start/Goal positions.`);
            }
          }
        } else {
          const res = await api.plan(scene, effectiveConfig);
          if (!cancelled) {
            setPlanResult(res);
            if (res.status !== 'Found') {
              setErrorMsg(`No valid route (${res.status}) — adjust NFZ or Start/Goal positions.`);
            }
          }
        }
      } catch (err: unknown) {
        if (!cancelled) {
          setErrorMsg(err instanceof Error ? err.message : String(err));
        }
      }
    };
    void run();
    return () => {
      cancelled = true;
    };
  }, [scene, config, mode]);

  // Real-time 60fps causal UAV flight simulation loop (stops cleanly on arrival at Goal G)
  useEffect(() => {
    if (!isPlaying) return;
    let rafId = 0;
    let last = performance.now();
    const tick = (now: number): void => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      setSweepAngle((a) => (a + dt * 1.65) % (Math.PI * 2));
      setPlayback((prev) => {
        const next = prev + dt * 0.085;
        if (next >= 1) {
          setIsPlaying(false);
          return 1;
        }
        return next;
      });
      rafId = requestAnimationFrame(tick);
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [isPlaying]);

  const handleLoadScenario = useCallback(
    async (scenarioPath: string, forceSimulate = false) => {
      const api = window.uavEngine;
      if (!api) return;
      setSelectedScenarioPath(scenarioPath);
      try {
        const loaded = await api.loadScenario(scenarioPath);
        setScene(loaded.scenario);
        setIsSceneCustomized(false);
        setConfig((prev) => ({ ...prev, risk_weight: loaded.scenario.default_risk_weight }));
        if (forceSimulate || loaded.scenario.popup_threats.length > 0) {
          setMode('simulate');
          setHasLaunched(true);
          setPlayback(0);
          setIsPlaying(true);
        } else {
          if (mode === 'simulate') {
            setMode('plan');
          }
          setIsPlaying(false);
          setHasLaunched(false);
          setPlayback(0.48);
        }
      } catch (err: unknown) {
        setErrorMsg(err instanceof Error ? err.message : String(err));
      }
    },
    [mode]
  );

  const handleModeChange = useCallback(
    (nextMode: WorkspaceMode) => {
      if (nextMode === 'simulate') {
        if (!isSceneCustomized && scene && scene.popup_threats.length === 0) {
          const popupScenario = scenarios.find((s) => s.has_popups);
          if (popupScenario) {
            void handleLoadScenario(popupScenario.path, true);
            return;
          }
        }
        setMode('simulate');
        setHasLaunched(true);
        setPlayback(0);
        setIsPlaying(true);
        return;
      }

      setMode(nextMode);
      setIsPlaying(false);
      setHasLaunched(false);
      setPlayback(0.48);
    },
    [handleLoadScenario, isSceneCustomized, scene, scenarios]
  );

  const handleTogglePlay = useCallback(() => {
    if (isPlaying) {
      setIsPlaying(false);
      return;
    }
    if (!hasLaunched || playback >= 0.99) {
      setPlayback(0);
      setHasLaunched(true);
    }
    setIsPlaying(true);
  }, [hasLaunched, isPlaying, playback]);

  const handleScrub = useCallback((clientX: number) => {
    const bar = scrubberRef.current;
    if (!bar) return;
    const rect = bar.getBoundingClientRect();
    if (rect.width <= 0) return;
    const ratio = Math.max(0, Math.min(1, (clientX - rect.left) / rect.width));
    setHasLaunched(true);
    setPlayback(ratio);
  }, []);

  const handleCellClick = useCallback(
    (pos: GridPos) => {
      setIsSceneCustomized(true);
      if (activeTool === 'radar' && mode === 'simulate') {
        const refPath = simResult?.initial_path ?? planResult?.path ?? [];
        const isMidFlight = hasLaunched && playback > 0.04 && playback < 0.9;
        const trigger = isMidFlight
          ? Math.max(0.05, Math.min(0.88, playback))
          : Math.max(0.1, Math.min(0.78, computeClosestPathRatio(refPath, pos) - 0.14));

        setScene((prev) => {
          if (!prev) return prev;
          const id = `POPUP-${prev.popup_threats.length + 1}`;
          return {
            ...prev,
            popup_threats: [
              ...prev.popup_threats,
              {
                trigger,
                threat: {
                  id,
                  x: pos.x,
                  y: pos.y,
                  radius: 8.5,
                  intensity: 6.5,
                  falloff: 'gaussian',
                  masked: true,
                },
              },
            ],
          };
        });

        if (!isMidFlight) {
          setHasLaunched(true);
          setPlayback(0);
          setIsPlaying(true);
        }
        return;
      }

      setScene((prev) => {
        if (!prev) return prev;
        if (activeTool === 'radar') {
          const id = `SAM-${prev.threats.length + 1}`;
          return {
            ...prev,
            threats: [
              ...prev.threats,
              {
                id,
                x: pos.x,
                y: pos.y,
                radius: 8.0,
                intensity: 5.5,
                falloff: 'gaussian',
                masked: true,
              },
            ],
          };
        }
        if (activeTool === 'nfz') {
          return {
            ...prev,
            nfz_circles: [...prev.nfz_circles, { x: pos.x, y: pos.y, radius: 1.5 }],
          };
        }
        if (activeTool === 'start' && prev.waypoints.length >= 2) {
          const next = [...prev.waypoints];
          next[0] = pos;
          return { ...prev, waypoints: next };
        }
        if (activeTool === 'goal' && prev.waypoints.length >= 2) {
          const next = [...prev.waypoints];
          next[next.length - 1] = pos;
          return { ...prev, waypoints: next };
        }
        if (activeTool === 'waypoint' && prev.waypoints.length >= 2) {
          const next = [...prev.waypoints];
          next.splice(next.length - 1, 0, pos);
          return { ...prev, waypoints: next };
        }
        return prev;
      });
    },
    [activeTool, hasLaunched, mode, planResult?.path, playback, simResult?.initial_path]
  );

  const handleExportSvg = async (): Promise<void> => {
    const api = window.uavEngine;
    if (!api || !scene) return;
    try {
      const res = await api.exportSvg(mode === 'simulate' ? 'simulate' : 'plan', scene, config);
      if (res.exported && res.path) {
        setExportNotice(`Saved SVG → ${res.path}`);
        setTimeout(() => setExportNotice(null), 3500);
      }
    } catch (err: unknown) {
      setErrorMsg(err instanceof Error ? err.message : String(err));
    }
  };

  const handleApplyAutoPolicy = async (): Promise<void> => {
    const api = window.uavEngine;
    if (!api || !scene) return;
    try {
      const rec = await api.recommendPolicy(scene);
      setConfig((prev) => ({
        ...prev,
        algorithm: 'astar',
        risk_weight: rec.risk_weight,
        heuristic_weight: rec.heuristic_weight,
      }));
      setExportNotice(
        `Trained Policy [${rec.regime}] → λ=${rec.risk_weight.toFixed(1)}, w=${rec.heuristic_weight.toFixed(2)} (${rec.trained_scenarios} scenarios)`
      );
      setTimeout(() => setExportNotice(null), 4000);
    } catch (err: unknown) {
      setErrorMsg(err instanceof Error ? err.message : String(err));
    }
  };

  const activeMap = mode === 'simulate' ? simResult?.map ?? null : planResult?.map ?? null;
  const activeTelemetry = mode === 'simulate' ? simResult?.telemetry : planResult?.telemetry;
  const activeRuntimeUs = mode === 'simulate' ? simResult?.runtime_us ?? 0 : planResult?.runtime_us ?? 0;
  const activeExpanded =
    mode === 'simulate' ? simResult?.nodes_expanded ?? 0 : planResult?.nodes_expanded ?? 0;
  const activeSteps =
    mode === 'simulate' ? simResult?.step_telemetry : planResult?.step_telemetry;

  const isLivePlayback = hasLaunched && (isPlaying || playback < 0.995);
  const liveStep = useMemo(
    () => (isLivePlayback ? sampleStepTelemetry(activeSteps, playback) : null),
    [activeSteps, isLivePlayback, playback]
  );

  const simTotalSteps = Math.max(1, (simResult?.flown_path.length ?? 1) - 1);
  const hasTriggeredAnyPopup =
    mode === 'simulate' &&
    (simResult?.replan_events ?? []).some(
      (evt) => !isLivePlayback || playback * simTotalSteps >= evt.step_index
    );

  const displayDistanceKm = liveStep
    ? liveStep.d
    : activeTelemetry?.smoothed_distance_km ?? null;
  const displayTimeText = liveStep ? formatClock(liveStep.t) : activeTelemetry?.ete ?? '—';
  const displaySurvivePct = liveStep
    ? liveStep.s
    : activeTelemetry?.survival_probability_pct ?? null;
  const displayFuelPct = liveStep
    ? liveStep.f
    : activeTelemetry?.fuel_remaining_pct ?? null;

  const survivePct = displaySurvivePct ?? 100;
  const surviveTone =
    survivePct >= 88 ? 'text-[#10b981]' : survivePct >= 65 ? 'text-[#f59e0b]' : 'text-[#ef4444]';

  return (
    <div className="flex h-screen w-screen flex-col bg-[#09090b] text-[#fafafa]">
      {/* Top Command Bar — Obsidian / Blueprint hairline framing */}
      <header className="drag-region flex h-12 shrink-0 items-center justify-between border-b border-[#27272a] bg-[#111113] pl-20 pr-4">
        <div className="no-drag flex items-center gap-3">
          <div className="flex items-center gap-2">
            <span className="inline-block h-2 w-2 rounded-full bg-[#10b981]" />
            <span className="text-[13px] font-semibold tracking-tight text-[#fafafa]">
              UAV Mission Studio
            </span>
          </div>
          <span className="text-[#3f3f46]">/</span>
          <select
            aria-label="Select tactical scenario"
            value={selectedScenarioPath}
            onChange={(e) => void handleLoadScenario(e.target.value)}
            className="rounded-[3px] border border-[#27272a] bg-[#09090b] px-2.5 py-1 text-[12px] text-[#e4e4e7] outline-none focus:border-[#3f3f46]"
          >
            {scenarios.map((sc) => (
              <option key={sc.path} value={sc.path}>
                {sc.name} ({sc.width}×{sc.height})
              </option>
            ))}
          </select>
        </div>

        {/* Center Segmented Mode Switcher */}
        <div className="no-drag flex items-center rounded-[3px] border border-[#27272a] bg-[#09090b] p-0.5 text-[11.5px]">
          {(['plan', 'compare', 'simulate'] as const).map((m) => (
            <button
              key={m}
              type="button"
              onClick={() => handleModeChange(m)}
              className={`btn-tactile rounded-[2px] px-3 py-1 font-medium capitalize ${
                mode === m
                  ? 'bg-[#27272a] text-[#fafafa]'
                  : 'text-[#71717a] hover:text-[#e4e4e7]'
              }`}
            >
              {m === 'plan' ? 'Mission Plan' : m === 'compare' ? 'A* vs Dijkstra' : 'Pop-Up Sim'}
            </button>
          ))}
        </div>

        {/* Right Actions */}
        <div className="no-drag flex items-center gap-2">
          {engineInfo && (
            <span className="hidden rounded-[2px] border border-[#27272a] bg-[#09090b] px-2 py-1 text-[10.5px] text-[#a1a1aa] font-tabular lg:inline-block">
              {engineInfo.cpp_standard} · {(activeRuntimeUs / 1000).toFixed(2)} ms
            </span>
          )}
          <button
            type="button"
            onClick={handleTogglePlay}
            className="btn-tactile flex items-center gap-1.5 rounded-[3px] border border-[#27272a] bg-[#16161a] px-2.5 py-1 text-[11.5px] font-medium text-[#fafafa] hover:border-[#3f3f46]"
          >
            {isPlaying ? <Pause className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
            {isPlaying ? 'Pause' : 'Fly'}
          </button>
          <button
            type="button"
            onClick={() => void handleExportSvg()}
            className="btn-tactile flex items-center gap-1.5 rounded-[3px] border border-[#27272a] bg-[#fafafa] px-2.5 py-1 text-[11.5px] font-semibold text-[#09090b] hover:bg-[#e4e4e7]"
          >
            <Download className="h-3.5 w-3.5" />
            Export SVG
          </button>
        </div>
      </header>

      {/* Main 2-Column Workspace */}
      <div className="flex min-h-0 flex-1">
        {/* Left Inspector Rail */}
        <aside className="flex w-[284px] shrink-0 flex-col overflow-y-auto border-r border-[#27272a] bg-[#111113]">
          {/* Interactive Edit Tool Palette */}
          <section className="border-b border-[#27272a] p-3.5">
            <div className="mb-2 flex items-center justify-between">
              <span className="text-[10px] font-semibold tracking-wider text-[#71717a] uppercase font-tabular">
                Map Editor Tool
              </span>
              <button
                type="button"
                onClick={() => selectedScenarioPath && void handleLoadScenario(selectedScenarioPath)}
                title="Reset scenario"
                className="btn-tactile flex items-center gap-1 text-[10.5px] text-[#71717a] hover:text-[#fafafa]"
              >
                <RotateCcw className="h-3 w-3" /> Reset
              </button>
            </div>
            <div className="grid grid-cols-3 gap-1.5">
              {(
                [
                  ['inspect', 'Inspect', Crosshair],
                  ['radar', '+ Radar', Radar],
                  ['nfz', '+ NFZ', ShieldAlert],
                  ['start', 'Move S', MapPin],
                  ['goal', 'Move G', Flag],
                  ['waypoint', '+ WP', Layers],
                ] as const
              ).map(([tool, label, Icon]) => (
                <button
                  key={tool}
                  type="button"
                  onClick={() => setActiveTool(tool)}
                  className={`btn-tactile flex items-center justify-center gap-1 rounded-[2px] border py-1.5 text-[11px] font-medium ${
                    activeTool === tool
                      ? 'border-[#3b82f6] bg-[#3b82f6]/15 text-[#fafafa]'
                      : 'border-[#27272a] bg-[#09090b] text-[#a1a1aa] hover:border-[#3f3f46] hover:text-[#fafafa]'
                  }`}
                >
                  <Icon className="h-3 w-3" />
                  {label}
                </button>
              ))}
            </div>
          </section>

          {/* Planner Parameters */}
          <section className="space-y-3 border-b border-[#27272a] p-3.5">
            <div className="flex items-center justify-between">
              <span className="text-[10px] font-semibold tracking-wider text-[#71717a] uppercase font-tabular">
                Solver Parameters
              </span>
              <button
                type="button"
                onClick={() => void handleApplyAutoPolicy()}
                title="Apply trained 150-scenario C++20 Tactical Policy Model"
                className="btn-tactile flex items-center gap-1 text-[10.5px] text-[#3b82f6] hover:text-[#93c5fd]"
              >
                <Cpu className="h-3 w-3" /> Auto AI
              </button>
            </div>

            <div className="grid grid-cols-2 gap-2">
              <label className="text-[11px] text-[#a1a1aa]">
                Algorithm
                <select
                  value={config.algorithm}
                  onChange={(e) =>
                    setConfig((c) => ({
                      ...c,
                      algorithm: e.target.value as RunConfig['algorithm'],
                    }))
                  }
                  className="mt-1 w-full rounded-[2px] border border-[#27272a] bg-[#09090b] px-2 py-1 text-[11.5px] text-[#fafafa]"
                >
                  <option value="astar">A* Search</option>
                  <option value="dijkstra">Dijkstra</option>
                </select>
              </label>

              <label className="text-[11px] text-[#a1a1aa]">
                Heuristic
                <select
                  value={config.heuristic}
                  disabled={config.algorithm === 'dijkstra'}
                  onChange={(e) =>
                    setConfig((c) => ({
                      ...c,
                      heuristic: e.target.value as RunConfig['heuristic'],
                    }))
                  }
                  className="mt-1 w-full rounded-[2px] border border-[#27272a] bg-[#09090b] px-2 py-1 text-[11.5px] text-[#fafafa] disabled:opacity-40"
                >
                  <option value="octile">Octile</option>
                  <option value="euclidean">Euclidean</option>
                  <option value="manhattan">Manhattan</option>
                </select>
              </label>
            </div>

            <div>
              <div className="mb-1 flex justify-between text-[11px]">
                <span className="text-[#a1a1aa]">Risk Weight (λ)</span>
                <span className="font-semibold text-[#fafafa] font-tabular">
                  {config.risk_weight.toFixed(1)}
                </span>
              </div>
              <input
                type="range"
                min={0}
                max={15}
                step={0.5}
                value={config.risk_weight}
                onChange={(e) =>
                  setConfig((c) => ({ ...c, risk_weight: parseFloat(e.target.value) }))
                }
                className="blueprint-slider w-full"
              />
            </div>

            <div>
              <div className="mb-1 flex justify-between text-[11px]">
                <span className="text-[#a1a1aa]">Heuristic Inflation (w)</span>
                <span className="font-semibold text-[#fafafa] font-tabular">
                  {config.heuristic_weight.toFixed(2)}
                </span>
              </div>
              <input
                type="range"
                min={1}
                max={2.5}
                step={0.1}
                value={config.heuristic_weight}
                onChange={(e) =>
                  setConfig((c) => ({ ...c, heuristic_weight: parseFloat(e.target.value) }))
                }
                className="blueprint-slider w-full"
              />
            </div>

            <div className="flex items-center justify-between pt-1 text-[11.5px] text-[#a1a1aa]">
              <label className="flex cursor-pointer items-center gap-2">
                <input
                  type="checkbox"
                  checked={config.smooth}
                  onChange={(e) => setConfig((c) => ({ ...c, smooth: e.target.checked }))}
                  className="accent-[#3b82f6]"
                />
                LOS Smoothing
              </label>
              <label className="flex cursor-pointer items-center gap-2">
                <input
                  type="checkbox"
                  checked={config.record_explored}
                  onChange={(e) =>
                    setConfig((c) => ({ ...c, record_explored: e.target.checked }))
                  }
                  className="accent-[#3b82f6]"
                />
                Explored Set
              </label>
            </div>
          </section>

          {/* Wind Controls */}
          {scene && (
            <section className="space-y-2.5 border-b border-[#27272a] p-3.5">
              <div className="flex items-center justify-between">
                <span className="flex items-center gap-1.5 text-[10px] font-semibold tracking-wider text-[#71717a] uppercase font-tabular">
                  <Wind className="h-3 w-3" /> Ambient Wind (m/s)
                </span>
                <span className="text-[11px] text-[#a1a1aa] font-tabular">
                  {Math.hypot(
                    scene.flight_profile.wind_vx,
                    scene.flight_profile.wind_vy
                  ).toFixed(1)}{' '}
                  m/s
                </span>
              </div>
              <div className="grid grid-cols-2 gap-2">
                <div>
                  <span className="text-[10px] text-[#71717a] font-tabular">
                    Vx: {scene.flight_profile.wind_vx.toFixed(0)}
                  </span>
                  <input
                    type="range"
                    min={-18}
                    max={18}
                    step={1}
                    value={scene.flight_profile.wind_vx}
                    onChange={(e) =>
                      setScene((s) =>
                        s
                          ? {
                              ...s,
                              flight_profile: {
                                ...s.flight_profile,
                                wind_vx: parseFloat(e.target.value),
                              },
                            }
                          : s
                      )
                    }
                    className="blueprint-slider w-full"
                  />
                </div>
                <div>
                  <span className="text-[10px] text-[#71717a] font-tabular">
                    Vy: {scene.flight_profile.wind_vy.toFixed(0)}
                  </span>
                  <input
                    type="range"
                    min={-18}
                    max={18}
                    step={1}
                    value={scene.flight_profile.wind_vy}
                    onChange={(e) =>
                      setScene((s) =>
                        s
                          ? {
                              ...s,
                              flight_profile: {
                                ...s.flight_profile,
                                wind_vy: parseFloat(e.target.value),
                              },
                            }
                          : s
                      )
                    }
                    className="blueprint-slider w-full"
                  />
                </div>
              </div>
            </section>
          )}

          {/* Active Threat Emitters */}
          {scene && (
            <section className="flex-1 p-3.5">
              <div className="mb-2 flex items-center justify-between">
                <span className="text-[10px] font-semibold tracking-wider text-[#71717a] uppercase font-tabular">
                  Threat Emitters ({scene.threats.length + scene.popup_threats.length})
                </span>
              </div>
              <div className="space-y-1.5">
                {scene.popup_threats.map((pt, idx) => (
                  <div
                    key={`popup-${pt.threat.id}-${idx}`}
                    className="flex items-center justify-between rounded-[2px] border border-[#f59e0b]/40 bg-[#09090b] px-2.5 py-1.5 text-[11px]"
                  >
                    <div>
                      <div className="flex items-center gap-1.5 font-medium text-[#e4e4e7] font-tabular">
                        <span>{pt.threat.id}</span>
                        <span className="rounded-[2px] border border-[#f59e0b]/50 bg-[#f59e0b]/15 px-1 py-0 text-[8.5px] text-[#fcd34d]">
                          POP {Math.round(pt.trigger * 100)}%
                        </span>
                      </div>
                      <div className="text-[10px] text-[#71717a] font-tabular">
                        ({pt.threat.x},{pt.threat.y}) · R={pt.threat.radius.toFixed(1)} · I=
                        {pt.threat.intensity.toFixed(1)}
                      </div>
                    </div>
                    <div className="flex items-center gap-1.5">
                      <button
                        type="button"
                        onClick={() => {
                          setIsSceneCustomized(true);
                          setScene((s) => {
                            if (!s) return s;
                            const next = [...s.popup_threats];
                            next[idx] = {
                              ...next[idx],
                              threat: { ...next[idx].threat, masked: !next[idx].threat.masked },
                            };
                            return { ...s, popup_threats: next };
                          });
                        }}
                        className={`rounded-[2px] border px-1.5 py-0.5 text-[9.5px] font-tabular ${
                          pt.threat.masked
                            ? 'border-[#3b82f6]/60 bg-[#3b82f6]/15 text-[#93c5fd]'
                            : 'border-[#27272a] text-[#71717a]'
                        }`}
                      >
                        LOS
                      </button>
                      <button
                        type="button"
                        aria-label={`Remove ${pt.threat.id}`}
                        onClick={() => {
                          setIsSceneCustomized(true);
                          setScene((s) =>
                            s
                              ? { ...s, popup_threats: s.popup_threats.filter((_, i) => i !== idx) }
                              : s
                          );
                        }}
                        className="text-[#71717a] hover:text-[#ef4444]"
                      >
                        <Trash2 className="h-3.5 w-3.5" />
                      </button>
                    </div>
                  </div>
                ))}
                {scene.threats.map((t, idx) => (
                  <div
                    key={`${t.id}-${idx}`}
                    className="flex items-center justify-between rounded-[2px] border border-[#27272a] bg-[#09090b] px-2.5 py-1.5 text-[11px]"
                  >
                    <div>
                      <div className="font-medium text-[#e4e4e7] font-tabular">{t.id}</div>
                      <div className="text-[10px] text-[#71717a] font-tabular">
                        ({t.x},{t.y}) · R={t.radius.toFixed(1)} · I={t.intensity.toFixed(1)}
                      </div>
                    </div>
                    <div className="flex items-center gap-1.5">
                      <button
                        type="button"
                        onClick={() => {
                          setIsSceneCustomized(true);
                          setScene((s) => {
                            if (!s) return s;
                            const next = [...s.threats];
                            next[idx] = { ...next[idx], masked: !next[idx].masked };
                            return { ...s, threats: next };
                          });
                        }}
                        className={`rounded-[2px] border px-1.5 py-0.5 text-[9.5px] font-tabular ${
                          t.masked
                            ? 'border-[#3b82f6]/60 bg-[#3b82f6]/15 text-[#93c5fd]'
                            : 'border-[#27272a] text-[#71717a]'
                        }`}
                      >
                        LOS
                      </button>
                      <button
                        type="button"
                        aria-label={`Remove ${t.id}`}
                        onClick={() => {
                          setIsSceneCustomized(true);
                          setScene((s) =>
                            s ? { ...s, threats: s.threats.filter((_, i) => i !== idx) } : s
                          );
                        }}
                        className="text-[#71717a] hover:text-[#ef4444]"
                      >
                        <Trash2 className="h-3.5 w-3.5" />
                      </button>
                    </div>
                  </div>
                ))}
              </div>
            </section>
          )}
        </aside>

        {/* Center Interactive Tactical Canvas + Bottom Telemetry */}
        <main className="flex min-w-0 flex-1 flex-col">
          {errorMsg && (
            <div className="border-b border-[#ef4444]/40 bg-[#ef4444]/10 px-4 py-1.5 text-[11.5px] text-[#fca5a5] font-tabular">
              {errorMsg}
            </div>
          )}
          {exportNotice && (
            <div className="border-b border-[#10b981]/40 bg-[#10b981]/10 px-4 py-1.5 text-[11.5px] text-[#6ee7b7] font-tabular">
              {exportNotice}
            </div>
          )}

          <div className="min-h-0 flex-1">
            <TacticalCanvas
              map={activeMap}
              waypoints={scene?.waypoints ?? []}
              primaryPath={
                mode === 'simulate' ? simResult?.flown_path ?? [] : planResult?.path ?? []
              }
              smoothedPath={
                mode === 'simulate'
                  ? simResult?.smoothed_path ?? []
                  : planResult?.smoothed_path ?? []
              }
              preflightPath={mode === 'simulate' ? simResult?.initial_path ?? [] : []}
              preflightSmoothedPath={
                mode === 'simulate' ? simResult?.initial_smoothed_path ?? [] : []
              }
              exploredNodes={mode === 'simulate' ? [] : planResult?.explored_nodes ?? []}
              replanEvents={mode === 'simulate' ? simResult?.replan_events ?? [] : []}
              flightProfile={
                scene?.flight_profile ?? {
                  cell_size_m: 250,
                  cruise_speed_mps: 45,
                  survival_alpha: 0.08,
                  fuel_capacity_kg: 20,
                  fuel_burn_kg_per_km: 0.18,
                  wind_vx: 0,
                  wind_vy: 0,
                }
              }
              isSimulationMode={mode === 'simulate'}
              isPlaying={isPlaying}
              isLivePlayback={isLivePlayback}
              playbackProgress={playback}
              sweepAngleRad={sweepAngle}
              currentCellRisk={liveStep?.r ?? 0}
              activeTool={activeTool}
              onCellClick={handleCellClick}
            />
          </div>

          {/* Compare Drawer (when A* vs Dijkstra mode is active) */}
          {mode === 'compare' && planResult?.comparison && (
            <div className="border-t border-[#27272a] bg-[#111113] px-4 py-2.5">
              <div className="mb-1.5 text-[10px] font-semibold tracking-wider text-[#71717a] uppercase font-tabular">
                Head-to-Head Optimality &amp; Pruning Comparison (Live C++20)
              </div>
              <table className="w-full text-left text-[11px] font-tabular">
                <thead className="border-b border-[#27272a] text-[#71717a]">
                  <tr>
                    <th className="py-1 font-medium">Algorithm</th>
                    <th className="py-1 text-right font-medium">Total Cost</th>
                    <th className="py-1 text-right font-medium">Distance</th>
                    <th className="py-1 text-right font-medium">Cum. Risk</th>
                    <th className="py-1 text-right font-medium">Expanded</th>
                    <th className="py-1 text-right font-medium">Solve Time</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-[#27272a]/50">
                  {planResult.comparison.map((row) => (
                    <tr key={row.algorithm} className="text-[#e4e4e7]">
                      <td className="py-1 font-medium text-[#fafafa]">{row.algorithm}</td>
                      <td className="py-1 text-right">{row.total_cost.toFixed(2)}</td>
                      <td className="py-1 text-right">{row.distance.toFixed(2)}</td>
                      <td className="py-1 text-right">{row.risk.toFixed(2)}</td>
                      <td className="py-1 text-right">{row.nodes_expanded}</td>
                      <td className="py-1 text-right">{(row.runtime_us / 1000).toFixed(2)} ms</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          )}

          {/* Hairline Interactive Flight Timeline Scrubber (zero visual clutter) */}
          <div
            ref={scrubberRef}
            role="slider"
            aria-label="Flight simulation progress"
            aria-valuemin={0}
            aria-valuemax={100}
            aria-valuenow={Math.round(playback * 100)}
            tabIndex={0}
            onClick={(e) => handleScrub(e.clientX)}
            onMouseMove={(e) => {
              if (e.buttons === 1) handleScrub(e.clientX);
            }}
            className="relative h-[3px] shrink-0 cursor-pointer bg-[#27272a]"
          >
            <div
              className="h-full transition-[width] duration-75"
              style={{
                width: `${(hasLaunched ? playback : 1) * 100}%`,
                backgroundColor: mode === 'simulate' ? '#10b981' : '#3b82f6',
              }}
            />
            {mode === 'simulate' &&
              (simResult?.replan_events ?? []).map((evt, idx) => (
                <span
                  key={`${evt.threat_id}-${idx}`}
                  title={`Pop-up ${evt.threat_id}`}
                  className="pointer-events-none absolute top-0 h-full w-[3px] bg-[#f59e0b]"
                  style={{
                    left: `${Math.min(99, (evt.step_index / simTotalSteps) * 100)}%`,
                  }}
                />
              ))}
          </div>

          {/* Unified Hairline Telemetry Ribbon */}
          <footer className="grid shrink-0 grid-cols-6 divide-x divide-[#27272a] bg-[#111113]">
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                Distance
              </div>
              <div className="text-[14px] font-semibold text-[#fafafa] font-tabular">
                {displayDistanceKm !== null ? `${displayDistanceKm.toFixed(2)} km` : '—'}
              </div>
            </div>
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                Flight Time (ETE)
              </div>
              <div className="text-[14px] font-semibold text-[#fafafa] font-tabular">
                {displayTimeText}
              </div>
            </div>
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                {mode === 'simulate' ? 'Replanned P(Survive)' : 'P(Survive)'}
              </div>
              <div className={`text-[14px] font-semibold font-tabular ${surviveTone}`}>
                {displaySurvivePct !== null ? `${displaySurvivePct.toFixed(1)}%` : '—'}
                {mode === 'simulate' && simResult && hasTriggeredAnyPopup && (
                  <span className="ml-1.5 text-[10px] text-[#71717a]">
                    (blind {simResult.baseline_survive_pct.toFixed(1)}%)
                  </span>
                )}
              </div>
            </div>
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                Fuel Remaining
              </div>
              <div className="text-[14px] font-semibold text-[#fafafa] font-tabular">
                {displayFuelPct !== null ? `${displayFuelPct.toFixed(1)}%` : '—'}
              </div>
            </div>
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                Nodes Expanded
              </div>
              <div className="text-[14px] font-semibold text-[#fafafa] font-tabular">
                {activeExpanded}
              </div>
            </div>
            <div className="px-3.5 py-2.5">
              <div className="text-[9px] tracking-wider text-[#71717a] uppercase font-tabular">
                C++20 Solve Time
              </div>
              <div className="text-[14px] font-semibold text-[#fafafa] font-tabular">
                {(activeRuntimeUs / 1000).toFixed(2)} ms
              </div>
            </div>
          </footer>
        </main>
      </div>
    </div>
  );
};
