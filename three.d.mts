import type { Group, Object3D, Quaternion, Vector3 } from 'three';
import type { GeometryInput, PhysicsVehicle, VehiclePose, WheelPose } from './core.mjs';

export interface WheelRim {
  sharp: Object3D;
  blurred: Object3D;
  spokePitch: number;
}
export interface ThreeVehicleProfile {
  name?: string;
  wheels: readonly (string | Object3D)[];
  geometry?: GeometryInput;
  archPaint?: string;
  steering?: { nodes: readonly string[]; center?: [number, number, number]; tilt?: number };
  brakes?: readonly ({ disc: string; caliper: string } | null)[];
  cabinEye?: [number, number, number];
  prepare?(model: Object3D): void;
  prepareRim?(mesh: Object3D): WheelRim;
}
export interface ProjectionMask { uMin: number; vMin: number; cell: number; cols: number; rows: number; solid: Uint8Array }
export interface ThreeVehicleRig {
  root: Group;
  geometry: GeometryInput;
  wheels: Array<{ pivot: Group; spin: Group; rim?: WheelRim }>;
  steeringWheel: Group;
  cabinOffset: Vector3;
  cabinEye: Vector3 | null;
  airflowShape: { frontArea: number; sideArea: number; plan: ProjectionMask; side: ProjectionMask; height: number };
}
export function prepareLabVehicle(model: Object3D, profile: ThreeVehicleProfile): ThreeVehicleRig;
/** Select FL, FR, RL, RR nodes from the caller's GLTFLoader scene. */
export function prepareMappedVehicle(scene: Object3D, wheels: readonly Object3D[], name?: string): ThreeVehicleRig;
export function syncVehicleModel(rig: ThreeVehicleRig, vehicle: VehiclePose, frameSeconds?: number): void;

export interface CabinPose { x: number; y: number; z: number; pitch: number; yaw: number; roll: number }
export interface InterpolatedWheel extends WheelPose {
  point: Vector3; normal: Vector3; fx: Vector3; fy: Vector3; hub: Vector3; travel: Vector3;
  load: number; omega: number; spinDelta: number;
}
export interface InterpolatedPose extends VehiclePose {
  rotation: Quaternion;
  yaw: number;
  shake: number;
  time: number;
  cabin: CabinPose;
  wheelState: InterpolatedWheel[];
}
export class VehicleInterpolation {
  readonly pose: InterpolatedPose;
  reset(vehicle: PhysicsVehicle, cabin: CabinPose, time: number): void;
  push(vehicle: PhysicsVehicle, cabin: CabinPose, time: number, dt: number): void;
  sample(alpha: number): InterpolatedPose;
}
