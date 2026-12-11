import * as THREE from 'three';
import { createVehicleRig } from './src/lab/create-vehicle-rig.mjs';
import { createVehicleInterpolation } from './src/lab/create-vehicle-interpolation.mjs';

export const { prepareLabVehicle, prepareMappedVehicle, syncVehicleModel } = createVehicleRig(THREE);
export const VehicleInterpolation = createVehicleInterpolation(THREE);
