import * as THREE from '../../vendor/build/three.module.js';
import { createVehicleRig } from './create-vehicle-rig.mjs';

export const { prepareLabVehicle, prepareMappedVehicle, syncVehicleModel } = createVehicleRig(THREE);
