export interface GridPos {
  x: number;
  y: number;
}

export interface FlightProfile {
  cell_size_m: number;
  cruise_speed_mps: number;
  survival_alpha: number;
  fuel_capacity_kg: number;
  fuel_burn_kg_per_km: number;
  wind_vx: number;
  wind_vy: number;
}

export interface NoFlyRectSpec {
  x_min: number;
  y_min: number;
  x_max: number;
  y_max: number;
}

export interface NoFlyCircleSpec {
  x: number;
  y: number;
  radius: number;
}

export interface ElevationHillSpec {
  x: number;
  y: number;
  radius: number;
  peak_m: number;
  climb_cost: number;
  ceiling_nfz_m: number;
}

export interface ElevationRidgeSpec {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
  width: number;
  peak_m: number;
  climb_cost: number;
  ceiling_nfz_m: number;
}

export interface ThreatSpec {
  id: string;
  x: number;
  y: number;
  radius: number;
  intensity: number;
  falloff: 'gaussian' | 'linear' | 'inverse_square';
  masked: boolean;
}

export interface PopupThreatSpec {
  trigger: number;
  threat: ThreatSpec;
}

export interface SceneSpec {
  name: string;
  description: string;
  width: number;
  height: number;
  clearance: number;
  default_risk_weight: number;
  flight_profile: FlightProfile;
  waypoints: GridPos[];
  nfz_rects: NoFlyRectSpec[];
  nfz_circles: NoFlyCircleSpec[];
  nfz_cells?: GridPos[];
  elevation_hills: ElevationHillSpec[];
  elevation_ridges: ElevationRidgeSpec[];
  threats: ThreatSpec[];
  popup_threats: PopupThreatSpec[];
}

export interface RunConfig {
  algorithm: 'astar' | 'dijkstra';
  heuristic: 'octile' | 'euclidean' | 'manhattan' | 'zero';
  movement: '8-way' | '4-way';
  risk_weight: number;
  heuristic_weight: number;
  record_explored: boolean;
  smooth: boolean;
  compare: boolean;
}

export interface RadarPolygon {
  id: string;
  x: number;
  y: number;
  radius: number;
  intensity: number;
  masked: boolean;
  is_popup?: boolean;
  trigger_step?: number;
  poly: [number, number][];
}

export interface StepTelemetry {
  d: number;
  t: number;
  f: number;
  s: number;
  r: number;
}

export interface MapGeometry {
  width: number;
  height: number;
  max_elevation: number;
  elevation: number[];
  nfz_cells: GridPos[];
  buffer_cells: GridPos[];
  radar_polygons: RadarPolygon[];
}

export interface TelemetryData {
  distance_km: number;
  smoothed_distance_km: number;
  flight_time_sec: number;
  ete: string;
  fuel_used_kg: number;
  fuel_remaining_pct: number;
  survival_probability_pct: number;
  exposed_path_pct: number;
  max_elevation_m: number;
}

export interface ComparisonRow {
  algorithm: string;
  status: string;
  total_cost: number;
  distance: number;
  risk: number;
  nodes_expanded: number;
  runtime_us: number;
}

export interface PlanResponse {
  status: string;
  algorithm: string;
  total_cost: number;
  geometric_distance: number;
  smoothed_distance: number;
  cumulative_risk: number;
  max_cell_risk: number;
  nodes_expanded: number;
  nodes_generated: number;
  stale_pops: number;
  runtime_us: number;
  telemetry: TelemetryData;
  path: GridPos[];
  smoothed_path: GridPos[];
  step_telemetry?: StepTelemetry[];
  explored_nodes: GridPos[];
  map: MapGeometry;
  comparison?: ComparisonRow[];
}

export interface ReplanEvent {
  threat_id: string;
  x: number;
  y: number;
  step_index: number;
  runtime_us: number;
  nodes_expanded: number;
}

export interface SimulateResponse {
  status: string;
  algorithm: string;
  baseline_survive_pct: number;
  cumulative_risk: number;
  nodes_expanded: number;
  runtime_us: number;
  telemetry: TelemetryData;
  initial_path: GridPos[];
  initial_smoothed_path?: GridPos[];
  flown_path: GridPos[];
  smoothed_path: GridPos[];
  step_telemetry?: StepTelemetry[];
  replan_events: ReplanEvent[];
  map: MapGeometry;
}

export interface ScenarioListItem {
  file: string;
  path: string;
  name: string;
  description: string;
  width: number;
  height: number;
  has_popups: boolean;
}

export interface PingResponse {
  engine: string;
  version: string;
  cpp_standard: string;
}

export interface PolicyRecommendation {
  risk_weight: number;
  heuristic_weight: number;
  regime: string;
  trained_scenarios: number;
  trained_rollouts: number;
  features: number[];
}

export interface UavEngineBridgeApi {
  ping: () => Promise<PingResponse>;
  listScenarios: () => Promise<{ scenarios: ScenarioListItem[] }>;
  loadScenario: (scenarioPath: string) => Promise<{ scenario: SceneSpec }>;
  plan: (scene: SceneSpec, config: RunConfig) => Promise<PlanResponse>;
  simulate: (scene: SceneSpec, config: RunConfig) => Promise<SimulateResponse>;
  recommendPolicy: (scene: SceneSpec) => Promise<PolicyRecommendation>;
  exportSvg: (
    mode: 'plan' | 'simulate',
    scene: SceneSpec,
    config: RunConfig
  ) => Promise<{ exported: boolean; path?: string; canceled?: boolean }>;
}

declare global {
  interface Window {
    uavEngine?: UavEngineBridgeApi;
  }
}
