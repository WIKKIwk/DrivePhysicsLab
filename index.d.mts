import type { ThreeVehicleProfile } from './three.mjs';
export * from './core.mjs';
export { prepareLabVehicle, prepareMappedVehicle, syncVehicleModel, VehicleInterpolation } from './three.mjs';
export type { ThreeVehicleProfile, ThreeVehicleRig, CabinPose, InterpolatedPose } from './three.mjs';
export const DEFAULT_VEHICLE: 'mercedes300sl';
export const LAB_VEHICLE_MODELS: Record<typeof DEFAULT_VEHICLE, ThreeVehicleProfile & { name: string; asset: string }>;
