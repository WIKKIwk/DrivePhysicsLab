import type { ActorInputs, SOLVER_SETTINGS, TerrainSurface, VehicleGeometry, VehicleInput, VehicleSpawn,
  VehicleTuning, WheelId, WorldSnapshot } from './core.mjs';

export const SCENARIO_VERSION: 1;
type Triple = readonly [number, number, number];
interface TerrainBase { translationM?: Triple; surface?: TerrainSurface; friction?: number }
export type ScenarioTerrain = TerrainBase & ({ shape: 'box'; halfExtentsM: Triple } |
  { shape: 'trimesh'; verticesM: readonly number[]; indices: readonly number[] });
export interface ScenarioActor {
  id: string;
  spawn?: VehicleSpawn;
  geometry?: VehicleGeometry;
  tuning?: Partial<VehicleTuning>;
  automaticShift?: boolean;
}
export type ResetEvent = { tick: number; actorId: string; type: 'reset'; spawn?: VehicleSpawn };
export type ScenarioEvent = ResetEvent | { tick: number; actorId: string; type: 'input'; input: VehicleInput };
export interface Scenario {
  schemaVersion: 1;
  id: string;
  tickHz: number;
  durationTicks: number;
  terrain: readonly ScenarioTerrain[];
  actors: readonly ScenarioActor[];
  timeline: readonly ScenarioEvent[];
}
export type NormalizedScenario = Omit<Scenario, 'actors'> & { actors: readonly Required<ScenarioActor>[] };
export function validateScenario(source: unknown): NormalizedScenario;

export interface TraceFrame extends WorldSnapshot { inputs: ActorInputs; resets: readonly ResetEvent[] }
interface Sample { tick: number; timeS: number; actorId: string }
export interface VehicleRow extends Sample {
  xM: number; yM: number; zM: number; speedMps: number; sideSpeedMps: number; accelerationMps2: number;
  distanceM: number; yawRad: number; pitchRad: number; rollRad: number; steerRad: number; contacts: number; gear: number | null;
}
export interface WheelRow extends Sample {
  wheelId: WheelId; contact: boolean; lengthM: number; steeringRad: number; angularSpeedRadS: number;
  loadN: number; damperForceN: number; longitudinalForceN: number; lateralForceN: number; slipRatio: number; slipAngleRad: number | null;
}
export interface TelemetryUnits { vehicles: Readonly<Record<keyof VehicleRow, string>>; wheels: Readonly<Record<keyof WheelRow, string>> }
export interface Telemetry { schemaVersion: 1; units: TelemetryUnits; vehicles: VehicleRow[]; wheels: WheelRow[] }
export interface ExperimentManifest {
  schemaVersion: 1; scenarioVersion: 1; scenarioId: string; scenarioHash: string; checksum: string;
  hashAlgorithm: 'SHA-256'; engineVersion: string; rapierVersion: string;
  runtime: { name: 'node'; version: string; v8: string } | { name: 'browser'; userAgent: string };
  platform: { os: string; arch: string | null };
  tickHz: number; tickSeconds: number; durationTicks: number; durationS: number;
  solverSettings: typeof SOLVER_SETTINGS;
  actors: Array<{ id: string; geometryHash: string; tuningHash: string; automaticShift: boolean }>;
  telemetryUnits?: TelemetryUnits;
}
export interface ScenarioResult { checksum: string; manifest: ExperimentManifest; trace: TraceFrame[]; telemetry: Telemetry | null }
export function runScenario(source: unknown, options: { recordTelemetry: true }): Promise<ScenarioResult & { telemetry: Telemetry }>;
export function runScenario(source: unknown, options?: { recordTelemetry?: boolean }): Promise<ScenarioResult>;
export function telemetryCsv(telemetry: Telemetry, table: 'vehicles' | 'wheels'): string;
export const TRACE_TOLERANCES: Readonly<Record<string, number>>;
export interface Divergence { tick: number; path: string; expected: unknown; actual: unknown; delta?: number; tolerance?: number }
export function firstDivergentTick(expected: readonly TraceFrame[], actual: readonly TraceFrame[], tolerances?: Readonly<Record<string, number>>): Divergence | null;
export interface ConvergenceReport {
  scenarioId: string;
  durationS: number;
  runs: Array<{ tickHz: number; ticks: number; durationS: number; checksum: string }>;
  comparisons: Array<{ coarseHz: number; fineHz: number; maxDelta: { positionM: number; speedMps: number; wheelLoadN: number } }>;
}
export function timestepConvergence(source: unknown): Promise<ConvergenceReport>;
