import { clamp } from './core.mjs';

export const SHIFT_DURATION = 1.18;
const upshiftSpeed = [0, 4.5, 9, 15, 22, 31];
const downshiftSpeed = [0, 0, 3.1, 7.6, 13.6, 20.6, 29.6];
const gearAt = speed => speed < -.4 ? -1 : Math.abs(speed) < .4 ? 0 : 1 + upshiftSpeed.slice(1).filter(limit => speed > limit).length;
const smooth = t => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };

// Run after the physics tick. The selected gear and torque scale apply to
// the next interval, independent of how often a renderer draws the car.
export class DrivetrainControl {
  constructor() { this.reset(); }

  reset(vehicle = {}) {
    const gear = gearAt((vehicle.speed || 0) / (vehicle.speedMultiplier || 1));
    this.shift = { gear, fromGear: gear, toGear: gear, phase: 1, engagement: 0, driveScale: 1 };
    this.elapsed = SHIFT_DURATION;
    this.cooldown = 0;
  }

  controls(input) {
    return { ...input, gear: input.gear ?? this.shift.gear, driveScale: input.driveScale ?? this.shift.driveScale };
  }

  step(dt, vehicle, input) {
    const { shift } = this;
    const direction = vehicle.dynamics?.driveDirection;
    const speed = (direction === undefined ? vehicle.speed || 0 : direction * Math.hypot(vehicle.speed, vehicle.sideSpeed)) /
      (vehicle.speedMultiplier || 1);
    this.cooldown = Math.max(0, this.cooldown - dt);
    if (this.elapsed >= SHIFT_DURATION && this.cooldown === 0) {
      let next = shift.gear;
      if (speed < -.4) next = -1;
      else if (Math.abs(speed) < .4) next = input.gas ? 1 : input.brake ? -1 : 0;
      else if (vehicle.tuning?.engineMode === 'rated' && vehicle.dynamics?.ratedForwardGear) {
        next = vehicle.dynamics.ratedForwardGear(speed, next);
      } else if (next < 1) next = gearAt(speed);
      else if (upshiftSpeed[next] && speed > upshiftSpeed[next]) next++;
      else if (next > 1 && speed < downshiftSpeed[next]) next--;
      if (next !== shift.gear) {
        shift.fromGear = shift.gear;
        shift.toGear = next;
        this.elapsed = 0;
        this.cooldown = SHIFT_DURATION + .10;
      }
    }
    this.elapsed = Math.min(SHIFT_DURATION, this.elapsed + dt);
    const phase = this.elapsed / SHIFT_DURATION;
    shift.phase = phase;
    if (phase >= .66) shift.gear = shift.toGear;
    shift.engagement = shift.toGear !== 0 && phase > .56 && phase < .83 ? Math.sin((phase - .56) / .27 * Math.PI) : 0;
    // Keep launch responsive and unload the driven wheels on a rolling shift.
    const changing = shift.fromGear !== shift.toGear && shift.fromGear !== 0 && shift.toGear !== 0;
    const clutch = changing ? smooth((phase - .26) / .08) * (1 - smooth((phase - .60) / .10)) : 0;
    shift.driveScale = 1 - .65 * clutch + (changing ? shift.engagement * .08 : 0);
  }
}
