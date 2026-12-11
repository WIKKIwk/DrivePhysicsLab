import { rotate } from '../shared/physics.mjs';
import { REFERENCE_FRONT_AREA_M2, REFERENCE_SIDE_AREA_M2 } from '../shared/vehicle-geometry.mjs';

export const airDensity = 1.225; // kg/m³ at standard sea level
export const aeroDefaults = {
  dragCoefficient: .312, frontLiftCoefficient: 0, rearLiftCoefficient: 0, windSpeed: 0, windBearing: 0,
};

export class LabAerodynamics {
  constructor(geometry) {
    // Every GLB supplies its measured projected areas. Unmeshed test rigs use a reference sedan.
    this.frontArea = geometry.frontArea ?? REFERENCE_FRONT_AREA_M2;
    this.sideArea = geometry.sideArea ?? REFERENCE_SIDE_AREA_M2;
    const [fl, fr, rl, rr] = geometry.wheels;
    this.frontZ = (fl.z + fr.z) / 2;
    this.rearZ = (rl.z + rr.z) / 2;
    this.reset();
  }

  reset() {
    this.air = { x: 0, y: 0, z: 0 };
    this.speed = this.drag = this.frontLift = this.rearLift = 0;
  }

  configure(tuning) {
    // Map bearing points downwind, clockwise from north.
    const angle = tuning.windBearing * Math.PI / 180;
    this.windX = tuning.windSpeed * Math.sin(angle);
    this.windZ = -tuning.windSpeed * Math.cos(angle);
  }

  prepare({ chassis, velocity, rotation, tuning }) {
    const inverse = { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w };
    const flow = rotate({ x: this.windX - velocity.x, y: -velocity.y, z: this.windZ - velocity.z }, inverse);
    this.air = flow;
    this.speed = Math.hypot(flow.x, flow.y, flow.z);
    const dragZ = .5 * airDensity * this.frontArea * tuning.dragCoefficient * flow.z * Math.abs(flow.z);
    // Cross-flow approximation with unit broadside drag coefficient.
    const dragX = .5 * airDensity * this.sideArea * flow.x * Math.abs(flow.x);
    const drag = rotate({ x: dragX, y: 0, z: dragZ }, rotation);
    this.drag = Math.hypot(dragX, dragZ);
    const qA = .5 * airDensity * this.frontArea * Math.max(0, flow.z) ** 2;
    this.frontLift = qA * tuning.frontLiftCoefficient;
    this.rearLift = qA * tuning.rearLiftCoefficient;
    const lifts = [];
    if (this.frontLift || this.rearLift) {
      const origin = chassis.translation();
      for (const [z, lift] of [[this.frontZ, this.frontLift], [this.rearZ, this.rearLift]]) {
        const arm = rotate({ x: 0, y: 0, z }, rotation);
        lifts.push({ force: rotate({ x: 0, y: lift, z: 0 }, rotation),
          point: { x: origin.x + arm.x, y: origin.y + arm.y, z: origin.z + arm.z } });
      }
    }
    return { drag, lifts };
  }

  applyPrepared(chassis, { drag, lifts }) {
    chassis.addForce(drag, true);
    for (const { force, point } of lifts) chassis.addForceAtPoint(force, point, true);
  }

  apply(vehicle) {
    this.applyPrepared(vehicle.chassis, this.prepare(vehicle));
  }
}
