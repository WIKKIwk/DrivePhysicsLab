export interface Vector3 { x: number; y: number; z: number }
export interface Rotation extends Vector3 { w: number }
export type WheelId = 'FL' | 'FR' | 'RL' | 'RR';
export type Gear = -1 | 0 | 1 | 2 | 3 | 4 | 5 | 6;
export type TerrainSurface = 'paved' | 'dirt';
export type RoadCondition = 'dry' | 'wet' | 'snow' | 'ice';
export const WHEEL_ORDER: readonly ['FL', 'FR', 'RL', 'RR'];
export const GEOMETRY_VERSION: 1;
export const PHYSICS_TICK_SECONDS: number;

export interface WheelHardpoint {
  id?: WheelId;
  front?: boolean;
  x: number;
  y?: number;
  z: number;
  radius?: number;
  width?: number;
  archAngleStep?: number;
  archLengths?: readonly number[];
  archSteering?: readonly [number, number];
}

export interface ResolvedWheel extends WheelHardpoint {
  id: WheelId;
  front: boolean;
  y: number;
  radius: number;
  width: number;
}

export interface ChassisHull {
  type: 'roundedConvexHull';
  radiusM: number;
  pointsM: readonly number[];
}

/** Chassis-local SI quantities, +Y up, −Z forward, +X right. */
export interface VehicleGeometry {
  schemaVersion: 1;
  wheelbase: number;
  originHeight: number;
  radius: number;
  restLength: number;
  steeringRatio: number;
  frontArea: number;
  sideArea: number;
  bodyScale: Vector3;
  wheels: readonly [ResolvedWheel, ResolvedWheel, ResolvedWheel, ResolvedWheel];
  chassisColliders: readonly ChassisHull[];
}

/** Legacy dimension data from an existing rig or the reference CAR. */
export interface LegacyGeometry {
  schemaVersion?: never;
  wheelbase: number;
  originHeight: number;
  radius: number;
  restLength: number;
  steeringRatio?: number;
  frontArea?: number;
  sideArea?: number;
  bodyScale?: Vector3;
  mass?: number;
  wheels: readonly WheelHardpoint[];
  chassisColliders?: readonly ChassisHull[];
}

export type GeometryInput = VehicleGeometry | LegacyGeometry;
export const CAR: LegacyGeometry & { mass: number; steeringRatio: number };
export function createVehicleGeometry(source?: GeometryInput): VehicleGeometry;

export interface VehicleTuning {
  dragCoefficient: number;
  frontLiftCoefficient: number;
  rearLiftCoefficient: number;
  windSpeed: number;
  windBearing: number;
  mass: number;
  frontWeight: number;
  centerHeight: number;
  engineLiters: number;
  engineMode: 'rated' | 'displacement';
  speedLimitKph: number;
  peakTorqueNm: number;
  peakPowerPs: number;
  drivetrain: 'fwd' | 'rwd' | 'awd';
  drive: number;
  brake: number;
  steering: number;
  steeringSpeedReduction: number;
  highSpeedSteering: number;
  grip: number;
  tractionControl: boolean;
  targetSlip: number;
  rearPeakSlipDeg: number;
  rearSlideGripPct: number;
  rearDiffLockPct: number;
  roadCondition: RoadCondition;
  frontSpring: number;
  rearSpring: number;
  frontAntiRoll: number;
  rearAntiRoll: number;
  rollAssist: number;
  damperProfile: 'linear' | 'digressive' | 'frequency' | 'adaptive';
  compression: number;
  rebound: number;
}
export const LAB_VEHICLE_DEFAULTS: Readonly<VehicleTuning>;

export interface VehicleInput {
  gas?: boolean;
  brake?: boolean;
  /** Normalized steering in [-1, 1]. */
  turn?: number;
  handbrake?: boolean;
  gear?: Gear;
  driveScale?: number;
}

export interface VehicleSpawn {
  x?: number;
  /** Road elevation at the spawn, in metres. */
  y?: number;
  z?: number;
  yaw?: number;
}

export interface StepEvent { impact: number; collision: number; acceleration: number }
export interface WheelPose { length: number; rotation: number; steering: number; contact: boolean; omega?: number }
export interface WheelSnapshot extends WheelPose {
  omega: number;
  load: number;
  damperForce: number;
  slipRatio: number;
  slipAngle: number | null;
  longitudinalForce: number;
  lateralForce: number;
}
export interface VehiclePose extends Vector3 {
  rotation: Readonly<Rotation>;
  steer: number;
  wheelState: readonly Readonly<WheelPose>[];
}
export interface VehicleSnapshot extends Readonly<VehiclePose> {
  readonly id: string;
  readonly tick: number;
  readonly velocity: Readonly<Vector3>;
  readonly yaw: number;
  readonly pitch: number;
  readonly roll: number;
  readonly speed: number;
  readonly sideSpeed: number;
  readonly grounded: number;
  readonly distance: number;
  readonly event: Readonly<StepEvent>;
  readonly wheelState: readonly Readonly<WheelSnapshot>[];
  readonly gear: Gear | null;
  readonly driveScale: number | null;
}
export interface ContactForceEvent { readonly a: string | null; readonly b: string | null; readonly forceN: number }
export interface WorldSnapshot {
  readonly tick: number;
  readonly time: number;
  readonly vehicles: readonly VehicleSnapshot[];
  readonly collisions: readonly ContactForceEvent[];
}

/** Supported Rapier interop surface. Runtime also exposes the full Rapier namespace. */
export interface ColliderDesc {
  setTranslation(x: number, y: number, z: number): this;
  setRotation(rotation: Rotation): this;
  setFriction(coefficient: number): this;
  setDensity(density: number): this;
  setSensor(sensor: boolean): this;
  setRestitution(restitution: number): this;
}
export interface RigidBodyDesc {
  setTranslation(x: number, y: number, z: number): this;
  setLinvel(x: number, y: number, z: number): this;
  setAngvel(velocity: Vector3): this;
  setGravityScale(scale: number): this;
  setAdditionalMass(mass: number): this;
}
export interface RigidBody {
  readonly handle: number;
  translation(): Vector3;
  rotation(): Rotation;
  linvel(): Vector3;
  angvel(): Vector3;
  mass(): number;
  setTranslation(position: Vector3, wake: boolean): void;
  setRotation(rotation: Rotation, wake: boolean): void;
  setLinvel(velocity: Vector3, wake: boolean): void;
  setAngvel(velocity: Vector3, wake: boolean): void;
  setEnabled(enabled: boolean): void;
  addForce(force: Vector3, wake: boolean): void;
  applyImpulse(impulse: Vector3, wake: boolean): void;
  recomputeMassPropertiesFromColliders(): void;
}
export interface Collider {
  readonly handle: number;
  userData?: unknown;
  setTranslation(position: Vector3): void;
  parent(): RigidBody | null;
}
export interface RapierWorld {
  timestep: number;
  gravity: Vector3;
  numSolverIterations: number;
  readonly integrationParameters: { maxCcdSubsteps: number };
  createCollider(description: ColliderDesc, parent?: RigidBody): Collider;
  createRigidBody(description: RigidBodyDesc): RigidBody;
  removeRigidBody(body: RigidBody): void;
  step(): void;
  free(): void;
}
export const RAPIER: {
  init(): Promise<void>;
  version(): string;
  readonly ColliderDesc: {
    cuboid(x: number, y: number, z: number): ColliderDesc;
    ball(radius: number): ColliderDesc;
    trimesh(vertices: Float32Array, indices: Uint32Array): ColliderDesc;
    roundConvexHull(vertices: Float32Array, radius: number): ColliderDesc | null;
  };
  readonly RigidBodyDesc: { dynamic(): RigidBodyDesc; fixed(): RigidBodyDesc; kinematicPositionBased(): RigidBodyDesc };
  readonly World: new (gravity: Vector3) => RapierWorld;
};
export function initPhysics(): Promise<void>;
export function createWorld(): RapierWorld;
export const SOLVER_SETTINGS: Readonly<{
  gravityMps2: Readonly<Vector3>;
  worldSolverIterations: number;
  maxCcdSubsteps: number;
  vehicleAdditionalSolverIterations: number;
}>;

export interface SimulationOptions { tickHz?: number; terrain?: readonly { collider: ColliderDesc; surface?: TerrainSurface }[] }
export interface ActorOptions { spawn?: VehicleSpawn; geometry?: GeometryInput; tuning?: Partial<VehicleTuning>; automaticShift?: boolean }
export type ActorInputs = Readonly<Record<string, VehicleInput>>;
export class SimulationWorld {
  /** Call initPhysics before using the constructor directly. */
  constructor(options?: SimulationOptions);
  readonly tick: number;
  readonly time: number;
  readonly tickSeconds: number;
  spawnVehicle(id: string, options?: ActorOptions): VehicleSnapshot;
  getVehicleSnapshot(id: string): VehicleSnapshot;
  resetVehicle(id: string, spawn?: VehicleSpawn): VehicleSnapshot;
  removeVehicle(id: string): void;
  step(inputs?: ActorInputs): WorldSnapshot;
  dispose(): void;
}
export function createSimulationWorld(options?: SimulationOptions): Promise<SimulationWorld>;

export class LabVehicleDynamics {
  constructor(geometry?: GeometryInput);
  readonly geometry: GeometryInput;
  readonly defaults: Readonly<VehicleTuning>;
  readonly wheels: ReadonlyArray<Omit<WheelSnapshot, 'steering'> & {
    contactPoint: Vector3 | null; contactNormal: Vector3 | null; contactForward: Vector3 | null;
    gripLimit: number; lateralGripLimit: number; force: number;
  }>;
  driveDirection: number;
  bodyShapes(): ColliderDesc[];
  ratedForwardGear(speed: number, gear?: number): Gear;
  drivenShaftSpeed(): number;
  speedometerKph(): number;
  reset(): void;
}
export class PhysicsVehicle implements VehiclePose {
  constructor(world: RapierWorld, spawn: VehicleSpawn & { x: number; z: number }, options: {
    dynamics: LabVehicleDynamics; tuning?: Partial<VehicleTuning>;
  });
  readonly world: RapierWorld;
  readonly geometry: GeometryInput;
  readonly dynamics: LabVehicleDynamics;
  readonly chassis: RigidBody;
  readonly colliders: readonly Collider[];
  readonly tyres: readonly Collider[];
  readonly tuning: VehicleTuning;
  readonly wheelState: readonly WheelPose[];
  x: number; y: number; z: number; yaw: number; pitch: number; roll: number;
  rotation: Rotation; velocity: Vector3; steer: number; speed: number; sideSpeed: number;
  grounded: number; distance: number; shake: number; audioAvailableForce: number; audioDriveForce: number;
  setTuning(tuning: Partial<VehicleTuning>): void;
  reset(spawn: VehicleSpawn & { x: number; z: number }): void;
  stop(): void;
  setVelocity(velocity: Vector3): void;
  steeringLimit(): number;
  steeringAngle(input: number): number;
  wheelSteering(index: number): number;
  readState(): void;
  step(dt: number, input?: VehicleInput): StepEvent & { previous: { x: number; z: number } };
  dispose(): void;
}

export interface ShiftState { gear: Gear; fromGear: Gear; toGear: Gear; phase: number; engagement: number; driveScale: number }
export interface DrivetrainVehicle {
  speed: number; sideSpeed: number; speedMultiplier?: number;
  tuning?: Pick<VehicleTuning, 'engineMode'>;
  dynamics?: { driveDirection?: number; ratedForwardGear?(speed: number, currentGear: Gear): Gear };
}
export class DrivetrainControl {
  readonly shift: ShiftState;
  reset(vehicle?: { speed?: number; speedMultiplier?: number }): void;
  controls(input: VehicleInput): VehicleInput & { gear: Gear; driveScale: number };
  step(dt: number, vehicle: DrivetrainVehicle, input: VehicleInput): void;
}
