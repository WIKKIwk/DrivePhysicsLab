import { CAR, RAPIER, rotate } from '../shared/physics.mjs';
import { LabAerodynamics, aeroDefaults } from './lab-aerodynamics.mjs';
import { clamp } from '../shared/core.mjs';
import { LAB_DAMPERS, LabDamper } from './lab-dampers.mjs';
import { LAB_ROADS, lateralTireImpulse, pavedTireImpulse } from './lab-tires.mjs';
import { minimumArchLength } from '../shared/arch-clearance.mjs';
import { referenceChassisColliders } from '../shared/vehicle-geometry.mjs';
import { forwardGears, overallGearRatio } from '../shared/vehicle-gearing.mjs';

const stockEngineLiters = 1.5;
const wattsPerMetricHorsepower = 735.49875;
const rpmToRadians = Math.PI / 30;
const drivelineEfficiency = .90;
export const MAX_SPEED_LIMIT_KPH = 500;
export const LAB_MASS_KG = Object.freeze({ min: 750, max: 6000 });

// Shaft torque share in front-left, front-right, rear-left, rear-right order.
export const LAB_DRIVETRAINS = Object.freeze({
  fwd: Object.freeze([.5, .5, 0, 0]),
  rwd: Object.freeze([0, 0, .5, .5]),
  awd: Object.freeze([.25, .25, .25, .25]),
});

export const LAB_DRIFT_SETUP = Object.freeze({
  drivetrain: 'rwd', tractionControl: false, steeringSpeedReduction: 0,
  rearPeakSlipDeg: 8, rearSlideGripPct: 70, rearDiffLockPct: 65,
});

export const LAB_VEHICLE_DEFAULTS = Object.freeze({
  ...aeroDefaults,
  mass: CAR.mass,
  frontWeight: .60,
  centerHeight: .59,
  engineLiters: stockEngineLiters,
  engineMode: 'displacement',
  speedLimitKph: MAX_SPEED_LIMIT_KPH,
  peakTorqueNm: 140,
  peakPowerPs: 105,
  drivetrain: 'fwd',
  drive: 1,
  brake: 1,
  steering: 1,
  steeringSpeedReduction: 1,
  highSpeedSteering: 1,
  grip: .98,
  tractionControl: false,
  targetSlip: .12,
  rearPeakSlipDeg: 6,
  rearSlideGripPct: 85,
  rearDiffLockPct: 0,
  roadCondition: 'dry',
  // Effective wheel rates and asymmetric damping for the sedan's heave response.
  frontSpring: 32,
  rearSpring: 28,
  frontAntiRoll: 9,
  rearAntiRoll: 5,
  rollAssist: 0,
  damperProfile: 'linear',
  compression: 1200,
  rebound: 2000,
});

const identity = { x: 0, y: 0, z: 0, w: 1 };
const unitScale = { x: 1, y: 1, z: 1 };
const wheelInertia = 1.2; // kg·m², estimated wheel and tyre assembly
const maxSpringForce = 14000; // N per corner
// Keyboard manoeuvring calibration, expressed as acceleration, speed and clutch take-up time.
const reverseAcceleration = 2.3; // m/s²
const reverseSpeed = 6; // m/s
const reverseTakeUp = .35; // s
const frontBrakeTorque = 1350, rearBrakeTorque = 760; // N·m per wheel
export const FULL_ASSIST_ROLL_LIMIT = 22 * Math.PI / 180;
export const FULL_ASSIST_PITCH_LIMIT = Math.PI / 4;
const axles = [[0, 1, 'frontAntiRoll'], [2, 3, 'rearAntiRoll']];
const neutralWheel = {
  contact: false, omega: 0, rotation: 0, load: 0, gripLimit: 0, lateralGripLimit: 0, force: 0, slipRatio: 0,
  rollingSpeed: null, contactSpeed: 0, slipAngle: null, longitudinalForce: 0, rollingResistanceTorque: 0,
  damperForce: 0, contactPoint: null, contactNormal: null, contactForward: null, lateralForce: 0, sideForce: 0,
};

const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
const frontPeakSlope = Math.tan(6 * Math.PI / 180);

export function bodySideslip({ speed, sideSpeed, grounded, dynamics }) {
  const forward = dynamics?.driveDirection ? dynamics.driveDirection > 0 : speed >= 0;
  return grounded && forward && Math.hypot(speed, sideSpeed) >= 1 ? Math.atan2(sideSpeed, speed) : null;
}
const cross = (a, b) => ({
  x: a.y * b.z - a.z * b.y,
  y: a.z * b.x - a.x * b.z,
  z: a.x * b.y - a.y * b.x,
});

function frictionImpulse(longitudinal, lateral, limit, lateralGrip) {
  const magnitude = Math.hypot(longitudinal, lateral / lateralGrip);
  const scale = magnitude > limit ? limit / magnitude : 1;
  return { longitudinal: longitudinal * scale, lateral: lateral * scale };
}

function headingRollRate(angular, pitch, yawSin, yawCos) {
  return (angular.x * yawSin + angular.z * yawCos) / Math.max(.3, Math.cos(pitch));
}

function fullAssistLateralGrip({ chassis, pitch, roll, yaw, tuning }) {
  if (tuning.rollAssist !== 1) return 1;

  // Ease the lateral tyre limit down as the body approaches the roll stop.
  const rate = headingRollRate(chassis.angvel(), pitch, Math.sin(yaw), Math.cos(yaw));
  const lean = Math.max(Math.abs(roll), Math.abs(roll + .16 * rate));
  const blend = clamp((lean / FULL_ASSIST_ROLL_LIMIT - .55) / .45, 0, 1);
  return 1 - .64 * blend * blend * (3 - 2 * blend);
}

function velocityImpulse(delta, gain, inverseMass) {
  return delta * gain / (1 + gain * inverseMass);
}

// Spring inputs are effective wheel rates. Rapier multiplies its spring
// coefficient by the chassis mass, so divide the SI rate by that mass.
export class LabVehicleDynamics {
  constructor(geometry = CAR) {
    this.geometry = geometry;
    this.aero = new LabAerodynamics(geometry);
    this.defaults = LAB_VEHICLE_DEFAULTS;
    this.bodyFriction = .30;
    this.wheels = geometry.wheels.map(() => ({ ...neutralWheel, length: geometry.restLength, damper: new LabDamper() }));
    this.rollAssistTorque = 0;
  }

  bodyShapes() {
    const shapes = this.geometry.chassisColliders ?? referenceChassisColliders(this.geometry);
    return shapes.map(({ pointsM, radiusM }) => {
      const hull = RAPIER.ColliderDesc.roundConvexHull(new Float32Array(pointsM), radiusM);
      if (!hull) throw new RangeError('Rapier rejected a chassis hull.');
      return hull;
    });
  }

  configure(vehicle) {
    const { chassis, controller, tuning } = vehicle;
    this.aero.configure(tuning);
    tuning.mass = Number.isFinite(tuning.mass) ? clamp(tuning.mass, LAB_MASS_KG.min, LAB_MASS_KG.max) : this.defaults.mass;
    const limit = Number.isFinite(tuning.speedLimitKph) ? Math.round(tuning.speedLimitKph) : MAX_SPEED_LIMIT_KPH;
    tuning.speedLimitKph = clamp(limit, 1, MAX_SPEED_LIMIT_KPH);
    this.speedLimitMps = tuning.speedLimitKph / 3.6;
    const { mass, frontWeight, centerHeight, frontSpring, rearSpring } = tuning;
    const { wheels, restLength, radius, bodyScale = unitScale } = this.geometry;
    this.road = Object.hasOwn(LAB_ROADS, tuning.roadCondition) ? LAB_ROADS[tuning.roadCondition] : LAB_ROADS.dry;
    const [frontLeft, frontRight, rearLeft, rearRight] = wheels;
    const frontAxle = (frontLeft.z + frontRight.z) / 2;
    const rearAxle = (rearLeft.z + rearRight.z) / 2;
    // Balance the cornering moment m*a*h against m*g*track/2. Interpolate
    // the track at the longitudinal centre of mass for unequal axle widths.
    const track = frontWeight * (frontRight.x - frontLeft.x) + (1 - frontWeight) * (rearRight.x - rearLeft.x);
    const stabilityFactor = track / (2 * centerHeight);
    this.cornerAcceleration = .72 * Math.abs(vehicle.world.gravity.y) * stabilityFactor;
    // Bring the keyboard steering correction in progressively when the tyres
    // have enough grip to lift the inside wheels before they slide.
    this.cornerSteeringBlend = clamp((tuning.grip * this.road.peak / stabilityFactor - 1) / .2, 0, 1)
      * Math.min(1, tuning.steeringSpeedReduction);
    const drivetrain = Object.hasOwn(LAB_DRIVETRAINS, tuning.drivetrain) ? tuning.drivetrain : LAB_VEHICLE_DEFAULTS.drivetrain;
    this.driveShares = LAB_DRIVETRAINS[drivetrain];
    // At 1 m/s without slip, each wheel turns at 1/r rad/s. Calibrate the
    // output-shaft pickup for the fitted driven tyres, including staggered sizes.
    const shaftSpeedAtOneMps = wheels.reduce((sum, wheel, i) => sum + this.driveShares[i] / (wheel.radius ?? radius), 0);
    this.speedometerRadius = 1 / shaftSpeedAtOneMps;
    this.shaftInverseInertia = this.driveShares.reduce((sum, share) => sum + share * share / wheelInertia, 0);
    this.rearPeakSlope = Math.tan(tuning.rearPeakSlipDeg * Math.PI / 180);
    const ratio = mass / CAR.mass;
    this.inertia = {
      x: 2400 * ratio * (.9 * bodyScale.z ** 2 + .1 * bodyScale.y ** 2),
      y: 2600 * ratio * (.9 * bodyScale.z ** 2 + .1 * bodyScale.x ** 2),
      z: 580 * ratio * (.65 * bodyScale.x ** 2 + .35 * bodyScale.y ** 2),
    };
    const halfWeight = mass * Math.abs(vehicle.world.gravity.y) / 2;
    this.reverseForceLimit = mass * reverseAcceleration;
    // A level-road moment balance gives the deceleration at which the trailing
    // axle unloads. Reserve 20% for transient pitch during service braking.
    const brakeLimit = .8 * (2 * halfWeight) * (rearAxle - frontAxle) / centerHeight;
    this.forwardBrakeLimit = brakeLimit * (1 - frontWeight);
    this.backwardBrakeLimit = brakeLimit * frontWeight;
    this.baseBrakeForce = wheels.reduce((force, wheel) =>
      force + (wheel.front ? frontBrakeTorque : rearBrakeTorque) / (wheel.radius ?? radius), 0);
    const frontSag = halfWeight * frontWeight / (frontSpring * 1000);
    const rearSag = halfWeight * (1 - frontWeight) / (rearSpring * 1000);
    const frontRadius = ((frontLeft.radius ?? radius) + (frontRight.radius ?? radius)) / 2;
    const rearRadius = ((rearLeft.radius ?? radius) + (rearRight.radius ?? radius)) / 2;
    const frontAnchorHeight = ((frontLeft.y ?? 0) + (frontRight.y ?? 0)) / 2;
    const rearAnchorHeight = ((rearLeft.y ?? 0) + (rearRight.y ?? 0)) / 2;
    const frontHeight = frontRadius - frontAnchorHeight - frontSag;
    const rearHeight = rearRadius - rearAnchorHeight - rearSag;
    const restHeight = restLength + frontHeight * frontWeight + rearHeight * (1 - frontWeight);
    chassis.setAdditionalMassProperties(mass, {
      x: (frontLeft.x + frontRight.x) / 2,
      y: centerHeight - restHeight,
      z: rearAxle - frontWeight * (rearAxle - frontAxle),
    }, this.inertia, identity, true);
    chassis.recomputeMassPropertiesFromColliders();
    chassis.setLinearDamping(0);
    chassis.setAngularDamping(0);

    const damperProfile = Object.hasOwn(LAB_DAMPERS, tuning.damperProfile) ? tuning.damperProfile : LAB_VEHICLE_DEFAULTS.damperProfile;
    for (const [i, wheel] of wheels.entries()) {
      this.wheels[i].nominalLoad = halfWeight * (wheel.front ? frontWeight : 1 - frontWeight);
      this.wheels[i].damper.select(damperProfile);
      controller.setWheelSuspensionStiffness(i, (wheel.front ? frontSpring : rearSpring) * 1000 / mass);
      controller.setWheelSuspensionCompression(i, 0);
      controller.setWheelSuspensionRelaxation(i, 0);
      // Combine Rapier's spring force with the selected damper and axle bar,
      // so the normal impulse and the tyre grip use the same wheel load.
      controller.setWheelMaxSuspensionForce(i, 0);
      controller.setWheelSideFrictionStiffness(i, 0);
      controller.setWheelFrictionSlip(i, 0);
      controller.setWheelEngineForce(i, 0);
      controller.setWheelBrake(i, 0);
    }
  }

  reset() {
    this.aero.reset();
    this.rollAssistTorque = 0;
    this.reverseEngagement = 0;
    this.brakePressure = 0;
    this.driveDirection = 0;
    for (const wheel of this.wheels) {
      Object.assign(wheel, neutralWheel, { length: this.geometry.restLength });
      wheel.damper.reset();
    }
  }

  // W/S select forward/reverse near a stop. Keep that selection when yaw
  // carries the nose past 90° to the path during a slide.
  selectDriveDirection(speed, sideSpeed, input) {
    if (Math.hypot(speed, sideSpeed) <= .6) {
      if (!(input.gas && input.brake)) this.driveDirection = input.gas ? 1 : input.brake ? -1 : 0;
    } else if (!this.driveDirection) {
      this.driveDirection = speed < 0 ? -1 : 1;
    }
    return this.driveDirection;
  }

  ratedForwardGear(_vehicleSpeed, currentGear = 0) {
    const wheelSpeed = this.drivenShaftSpeed();
    let gear = Math.max(1, currentGear);
    while (gear < forwardGears && wheelSpeed * overallGearRatio(gear) > 5900 * rpmToRadians) gear++;
    while (gear > 1 && wheelSpeed * overallGearRatio(gear - 1) < 5100 * rpmToRadians) gear--;
    return gear;
  }

  drivenShaftSpeed() {
    // Differential carrier speed is the mean of its two axle-shaft speeds.
    return Math.abs(this.wheels.reduce((sum, wheel, i) => sum + wheel.omega * this.driveShares[i], 0));
  }

  speedometerKph() {
    return this.drivenShaftSpeed() * this.speedometerRadius * 3.6;
  }

  wheelRoadTorque(index) {
    const wheel = this.wheels[index];
    if (!wheel.load) return 0;
    const radius = this.geometry.wheels[index].radius ?? this.geometry.radius;
    return wheel.longitudinalForce * radius + Math.sign(wheel.omega) * wheel.rollingResistanceTorque;
  }

  engineForce(request, tuning, speed, engagedGear, dt = 1 / 120) {
    if (!request) return 0;
    if (tuning.engineMode !== 'rated') {
      return request * tuning.drive * (tuning.engineLiters / stockEngineLiters);
    }
    const forward = engagedGear === undefined ? this.ratedForwardGear(speed) : Math.max(1, engagedGear);
    const ratio = overallGearRatio(request < 0 ? -1 : forward);
    // A slipping launch clutch keeps the crank above idle. At higher shaft
    // speeds the crank torque is bounded by both ratings, P = T * omega.
    const shaftSpeed = this.drivenShaftSpeed();
    const crankSpeed = Math.max(850 * rpmToRadians, shaftSpeed * ratio);
    const torque = Math.min(tuning.peakTorqueNm, tuning.peakPowerPs * wattsPerMetricHorsepower / crankSpeed);
    const shaftTorque = torque * ratio * drivelineEfficiency;
    const redline = 6500 * rpmToRadians / ratio;
    const limiterBand = 250 * rpmToRadians / ratio;
    // Integrate the linear rev-limiter ramp implicitly. J·Δω = (drive torque
    // − contact torque)·Δt. Using the measured contact reaction also lets a
    // loaded axle reach the limiter instead of cutting power early each tick.
    const direction = Math.sign(request);
    const roadDeceleration = this.driveShares.reduce((sum, share, i) =>
      sum + share * this.wheelRoadTorque(i) / wheelInertia, 0);
    const headroom = redline - shaftSpeed + direction * roadDeceleration * dt;
    const limiter = clamp(headroom / (limiterBand + dt * shaftTorque * this.shaftInverseInertia), 0, 1);
    return direction * shaftTorque * limiter / this.geometry.radius;
  }

  limitDriveForce(request, speed, dt, velocity) {
    // Ease off the accelerator over the final 0.25 m/s of ground speed.
    const headroom = this.speedLimitMps - Math.hypot(velocity.x, velocity.z);
    request *= clamp(headroom / .25, 0, 1);
    if (request >= 0) {
      this.reverseEngagement = 0;
      return request;
    }
    this.reverseEngagement = Math.min(1, this.reverseEngagement + dt / reverseTakeUp);
    const speedFraction = Math.max(0, -speed) / reverseSpeed;
    const available = this.reverseForceLimit * Math.max(0, 1 - speedFraction ** 2);
    return -Math.min(-request, available) * this.reverseEngagement;
  }

  limitGroundSpeed(chassis) {
    // Slopes and external forces can still accelerate the car with the throttle closed.
    const v = chassis.linvel();
    const speed = Math.hypot(v.x, v.z);
    if (speed <= this.speedLimitMps) return;
    const scale = this.speedLimitMps / speed;
    chassis.setLinvel({ x: v.x * scale, y: v.y, z: v.z * scale }, true);
  }

  limitTractionTorque(request, vehicle, dt) {
    const { speed, tuning } = vehicle;
    const direction = Math.sign(request);
    const acceleration = this.wheels.reduce((sum, wheel) => sum + wheel.longitudinalForce, 0) / vehicle.chassis.mass();
    let available = Math.abs(request);
    for (const [i, state] of this.wheels.entries()) {
      const share = this.driveShares[i];
      if (!share || !state.load) continue;
      const radius = this.geometry.wheels[i].radius ?? this.geometry.radius;
      const rollingSpeed = state.rollingSpeed ?? speed;
      // Under power, regulate excess tread speed in the selected direction.
      // Scale the allowance by speed in the contact plane: during a spin the
      // longitudinal projection alone crosses zero while the car is still moving.
      const forwardRolling = Math.max(0, direction * rollingSpeed);
      const targetTread = forwardRolling + tuning.targetSlip * Math.max(2.5, state.contactSpeed);
      const tread = direction * state.omega * radius;
      // Balance the last measured contact torque. Use the wheel inertia to
      // close the remaining tread-speed error over successive physics steps.
      const reaction = direction * state.longitudinalForce * radius;
      const spinAcceleration = direction * acceleration + (targetTread - tread) / dt;
      const wheelTorque = reaction + state.rollingResistanceTorque + wheelInertia * spinAcceleration / radius;
      available = Math.min(available, Math.max(0, wheelTorque) / share);
    }
    return direction * available;
  }

  limitCornerSteering(request, speed, highwayScale) {
    if (!this.cornerSteeringBlend || !request) return request;
    // Bicycle-model curvature: a = v² tan(steer) / wheelbase. Leave room
    // for transient roll when lock is applied abruptly under power.
    const safeAngle = Math.atan2(this.geometry.wheelbase * this.cornerAcceleration, speed * speed) * highwayScale;
    const excess = Math.max(0, Math.abs(request) - safeAngle);
    return request - Math.sign(request) * excess * this.cornerSteeringBlend;
  }

  suspensionContacts({ chassis, controller, rotation, tuning, tyres }, dt) {
    const { wheels, restLength } = this.geometry;
    const up = rotate({ x: 0, y: 1, z: 0 }, rotation);
    const contacts = this.wheels.map((state, i) => {
      const normal = controller.wheelIsInContact(i) ? controller.wheelContactNormal(i) : null;
      const alignment = normal ? dot(up, normal) : 0;
      state.contact = Boolean(normal && normal.y > .2 && alignment > .2);
      const wheel = wheels[i];
      const rawLength = state.contact ? controller.wheelSuspensionLength(i) : restLength;
      const minimum = minimumArchLength(wheel, controller.wheelSteering(i));
      state.length = Math.max(rawLength, minimum);
      tyres[i].setTranslationWrtParent({ x: wheel.x, y: (wheel.y ?? 0) - state.length, z: wheel.z });
      const point = state.contact ? controller.wheelContactPoint(i) : null;
      state.contactPoint = point;
      state.contactNormal = normal;
      const strokeSpeed = point ? -dot(chassis.velocityAtPoint(point), normal) / alignment : 0;
      const bodySpeed = point && state.damper.profile === 'adaptive'
        ? chassis.velocityAtPoint(controller.wheelHardPoint(i)).y : 0;
      state.damperForce = state.damper.force(strokeSpeed, bodySpeed, tuning, dt);
      state.load = 0;
      if (state.contact) {
        let spring = controller.wheelSuspensionForce(i) ?? 0;
        let bumpStop = Math.max(0, restLength - state.length - .18) * 80000;
        if (minimum > restLength - .23) {
          // The excess ray penetration loads the stop, while the main spring
          // only compresses through the travel the wheel actually has.
          const overTravel = state.length - rawLength;
          if (overTravel > 0) spring *= Math.max(0, restLength - minimum) / (restLength - rawLength);
          const rate = (wheel.front ? tuning.frontSpring : tuning.rearSpring) * 1000;
          const cushion = clamp(restLength - state.nominalLoad / rate - minimum, 0, .025);
          const compression = Math.max(0, minimum + cushion - rawLength);
          const engagement = Math.min(1, compression / Math.max(.001, cushion));
          bumpStop = rate * (3 * cushion * engagement ** 2 + 12 * overTravel)
            + engagement * Math.max(0, strokeSpeed) * Math.sqrt(rate * state.nominalLoad / 9.81);
        }
        state.load = clamp(spring + state.damperForce + bumpStop, 0, maxSpringForce);
      }
      return point ? { normal, point } : null;
    });

    for (const [leftIndex, rightIndex, key] of axles) {
      const left = this.wheels[leftIndex], right = this.wheels[rightIndex];
      if (!left.contact || !right.contact) continue;
      // Links transmit part of lateral load directly, before the springs roll.
      // Use last tick's actual tyre forces; transfer equal and opposite loads.
      const track = wheels[rightIndex].x - wheels[leftIndex].x;
      // A mesh supplies wheel dimensions but no suspension hardpoints. Use low
      // roll centres scaled to the tyre radius as a passenger-car approximation.
      const rollCenter = (wheels[leftIndex].radius ?? this.geometry.radius) * (wheels[leftIndex].front ? .10 : .18);
      const geometricTransfer = (left.sideForce + right.sideForce) * rollCenter / track;
      const barTransfer = (right.length - left.length) * tuning[key] * 1000;
      const transfer = clamp(geometricTransfer + barTransfer,
        -Math.min(left.load, maxSpringForce - right.load),
        Math.min(right.load, maxSpringForce - left.load));
      left.load += transfer;
      right.load -= transfer;
    }

    return contacts;
  }

  applySuspension(vehicle, dt, { contacts, aero }) {
    const { chassis } = vehicle;
    this.aero.applyPrepared(chassis, aero);
    contacts.forEach((contact, i) => {
      const load = this.wheels[i].load;
      if (!contact || !load) return;
      const { normal, point } = contact, impulse = load * dt;
      chassis.applyImpulseAtPoint({ x: normal.x * impulse, y: normal.y * impulse, z: normal.z * impulse }, point, true);
    });
  }

  prepareRollAssist({ chassis, rotation, roll, upY, tuning }) {
    this.rollAssistTorque = 0;
    if (!tuning.rollAssist || upY < .45) return;

    const supported = this.wheels.filter(wheel => wheel.load > 50);
    if (supported.length < 2) return;
    const load = supported.reduce((total, wheel) => total + wheel.load, 0);
    const axis = rotate({ x: 0, y: 0, z: 1 }, rotation);
    const rate = dot(chassis.angvel(), axis);
    const predicted = roll + rate * .20;
    const blend = clamp((Math.abs(predicted) - .10) / .22, 0, 1);
    if (!blend) return;

    // Give gameplay a bounded, grounded roll counter-moment before tip-up.
    const direction = Math.sign(predicted);
    const lean = Math.max(0, direction * roll - .10);
    const outwardRate = Math.max(0, direction * rate);
    const demand = (lean * 32 + outwardRate * 12) * this.inertia.z;
    const [frontLeft, frontRight, rearLeft, rearRight] = this.geometry.wheels;
    const halfTrack = (frontRight.x - frontLeft.x + rearRight.x - rearLeft.x) / 4;
    const limit = load * halfTrack * .80;
    const gain = blend * blend * (3 - 2 * blend);
    this.rollAssistTorque = -direction * tuning.rollAssist * gain * Math.min(demand, limit);
    const moment = this.rollAssistTorque;
    return { x: axis.x * moment, y: axis.y * moment, z: axis.z * moment };
  }

  constrainAttitude({ chassis, tuning }) {
    if (tuning.rollAssist !== 1) return;

    const rotation = chassis.rotation();
    const forward = rotate({ x: 0, y: 0, z: -1 }, rotation);
    const right = rotate({ x: 1, y: 0, z: 0 }, rotation);
    const up = rotate({ x: 0, y: 1, z: 0 }, rotation);
    const pitch = Math.asin(clamp(forward.y, -1, 1));
    const roll = Math.atan2(right.y, up.y);
    if (Math.abs(roll) < FULL_ASSIST_ROLL_LIMIT - 1e-5
      && Math.abs(pitch) < FULL_ASSIST_PITCH_LIMIT - 1e-5) return;

    const yaw = Math.atan2(-forward.x, -forward.z);
    const boundedRoll = clamp(roll, -FULL_ASSIST_ROLL_LIMIT, FULL_ASSIST_ROLL_LIMIT);
    const boundedPitch = clamp(pitch, -FULL_ASSIST_PITCH_LIMIT, FULL_ASSIST_PITCH_LIMIT);
    const poseChanged = boundedRoll !== roll || boundedPitch !== pitch;
    if (poseChanged) {
      // Intrinsic YXZ rotation preserves the forward heading while limiting lean.
      const sx = Math.sin(boundedPitch / 2), cx = Math.cos(boundedPitch / 2);
      const sy = Math.sin(yaw / 2), cy = Math.cos(yaw / 2);
      const sz = Math.sin(boundedRoll / 2), cz = Math.cos(boundedRoll / 2);
      chassis.setRotation({
        x: sx * cy * cz + cx * sy * sz,
        y: cx * sy * cz - sx * cy * sz,
        z: cx * cy * sz - sx * sy * cz,
        w: cx * cy * cz + sx * sy * sz,
      }, true);
    }

    const angular = chassis.angvel();
    const yawSin = Math.sin(yaw), yawCos = Math.cos(yaw);
    const pitchRate = angular.x * yawCos - angular.z * yawSin;
    const rollRate = headingRollRate(angular, pitch, yawSin, yawCos);
    const yawRate = angular.y + rollRate * Math.sin(pitch);
    const boundedPitchRate = Math.abs(pitch) >= FULL_ASSIST_PITCH_LIMIT - 1e-5 && pitch * pitchRate > 0 ? 0 : pitchRate;
    const boundedRollRate = Math.abs(roll) >= FULL_ASSIST_ROLL_LIMIT - 1e-5 && roll * rollRate > 0 ? 0 : rollRate;
    if (poseChanged || boundedPitchRate !== pitchRate || boundedRollRate !== rollRate) {
      // Remove outward rotation at the stop while retaining yaw and return motion.
      const horizontalRollRate = boundedRollRate * Math.cos(boundedPitch);
      chassis.setAngvel({
        x: boundedPitchRate * yawCos + horizontalRollRate * yawSin,
        y: yawRate - boundedRollRate * Math.sin(boundedPitch),
        z: -boundedPitchRate * yawSin + horizontalRollRate * yawCos,
      }, true);
    }
  }

  prepareSuspension(vehicle, dt, acceptsGround) {
    const { chassis, controller, rotation, tuning, tyres } = vehicle;
    const aero = this.aero.prepare(vehicle);

    for (const [index, wheel] of this.geometry.wheels.entries()) {
      const requested = vehicle.wheelSteering(index);
      const angle = wheel.archSteering ? clamp(requested, ...wheel.archSteering) : requested;
      const s = Math.sin(angle / 2) * Math.SQRT1_2, c = Math.cos(angle / 2) * Math.SQRT1_2;
      controller.setWheelSteering(index, angle);
      tyres[index].setRotationWrtParent({ x: s, y: s, z: c, w: c });
    }
    const filter = acceptsGround ?? (collider => collider.parent()?.handle !== chassis.handle);
    controller.updateVehicle(dt, undefined, undefined, filter);
    return { contacts: this.suspensionContacts(vehicle, dt), aero };
  }

  prepareTires(vehicle, dt, { drive, braking, handbrake }, contacts) {
    const { chassis, controller, rotation, tuning } = vehicle;
    const { wheels, radius: averageRadius } = this.geometry;
    const rollTorque = this.prepareRollAssist(vehicle);
    const assistGrip = fullAssistLateralGrip(vehicle);
    const rightAxis = rotate({ x: 1, y: 0, z: 0 }, rotation);
    const centre = chassis.worldCom();
    const inverseRotation = { x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w };
    const mass = chassis.mass();
    const impulses = [];
    let skid = 0;

    // Limit the available shaft torque before splitting it across the driven wheels.
    const driveLimit = tuning.engineMode === 'rated' ? 1 : clamp((205 - this.drivenShaftSpeed()) / 55, 0, 1);
    const requestedTorque = drive * averageRadius * driveLimit;
    const driveTorque = tuning.tractionControl && requestedTorque !== 0
      ? this.limitTractionTorque(requestedTorque, vehicle, dt) : requestedTorque;
    if (tuning.tractionControl) vehicle.audioDriveForce = Math.abs(driveTorque) / averageRadius;
    // The power-side clutch opposes the speed difference that would develop
    // under the two road torques, including when both wheels start at equal RPM.
    const lockCapacity = Math.abs(driveTorque * this.driveShares[2]) * tuning.rearDiffLockPct / 100;
    const speedDifference = this.wheels[2].omega - this.wheels[3].omega;
    const rearTransfer = clamp((wheelInertia * speedDifference / dt
      + this.wheelRoadTorque(3) - this.wheelRoadTorque(2)) / 2, -lockCapacity, lockCapacity);
    this.brakePressure = braking ? Math.min(1, this.brakePressure + dt / .18) : 0;
    const brakeForceLimit = vehicle.speed >= 0 ? this.forwardBrakeLimit : this.backwardBrakeLimit;
    const serviceBrake = this.brakePressure * Math.min(tuning.brake, brakeForceLimit / this.baseBrakeForce);

    for (const [index, wheel] of wheels.entries()) {
      const state = this.wheels[index];
      const radius = wheel.radius ?? averageRadius;
      const brake = serviceBrake * (wheel.front ? frontBrakeTorque : rearBrakeTorque)
        + (handbrake && !wheel.front ? 1650 : 0);
      let torque = driveTorque * this.driveShares[index];
      if (index === 2) torque -= rearTransfer;
      if (index === 3) torque += rearTransfer;
      const freeOmega = state.omega + torque / wheelInertia * dt;
      state.gripLimit = state.lateralGripLimit = state.force = state.sideForce = state.slipRatio = 0;
      state.rollingSpeed = null;
      state.contactSpeed = 0;
      state.slipAngle = null;
      state.contactForward = null;
      state.lateralForce = 0;
      state.longitudinalForce = state.rollingResistanceTorque = 0;

      if (!state.load) {
        const brakeDelta = brake / wheelInertia * dt;
        state.omega = Math.sign(freeOmega) * Math.max(0, Math.abs(freeOmega) - brakeDelta);
      } else {
        const { normal, point } = contacts[index];
        const angle = controller.wheelSteering(index);
        const direction = rotate({ x: -Math.sin(angle), y: 0, z: -Math.cos(angle) }, rotation);
        const normalSpeed = dot(direction, normal);
        const forward = {
          x: direction.x - normal.x * normalSpeed,
          y: direction.y - normal.y * normalSpeed,
          z: direction.z - normal.z * normalSpeed,
        };
        const norm = Math.hypot(forward.x, forward.y, forward.z);
        if (norm < .001) continue;
        forward.x /= norm; forward.y /= norm; forward.z /= norm;
        const side = cross(forward, normal);
        const lever = { x: point.x - centre.x, y: point.y - centre.y, z: point.z - centre.z };
        const inverseMass = axis => {
          const turn = rotate(cross(lever, axis), inverseRotation);
          return 1 / mass + turn.x ** 2 / this.inertia.x + turn.y ** 2 / this.inertia.y + turn.z ** 2 / this.inertia.z;
        };
        const patchVelocity = chassis.velocityAtPoint(point);
        const along = dot(patchVelocity, forward);
        const across = dot(patchVelocity, side);
        const divisor = Math.max(2.5, Math.abs(along));
        const alongMass = inverseMass(forward);
        state.contactSpeed = Math.hypot(along, across);
        if (state.contactSpeed >= 1) state.slipAngle = Math.atan2(across, Math.abs(along));
        const dirt = controller.wheelGroundObject(index)?.userData?.surface === 'dirt';
        const rollingTorque = (dirt ? .027 : .011) * state.load * radius;
        state.rollingResistanceTorque = rollingTorque;
        const brakeDelta = (brake + rollingTorque) / wheelInertia * dt;
        const limit = (dirt ? .62 : this.road.peak) * tuning.grip * state.load * dt;
        // Approximate the declining peak lateral friction coefficient above
        // nominal vertical load. The friction ellipse still shares grip with drive/brakes.
        const lateralGrip = assistGrip * clamp(1 - .04 * (state.load / state.nominalLoad - 1), .70, 1);
        const sideMass = inverseMass(side);
        const peakSlope = wheel.front ? frontPeakSlope : this.rearPeakSlope;
        const slidingFraction = wheel.front ? .85 : tuning.rearSlideGripPct / 100;
        const dirtLateral = dirt ? lateralTireImpulse(across, divisor, peakSlope, slidingFraction,
          limit * lateralGrip, sideMass) : 0;

        // First find the impulse with a stationary wheel. If the brake cannot
        // hold it there, solve for slip with its finite rotational inertia.
        const contactImpulse = (slipSpeed, invMass, lockedWheel) => {
          if (!dirt) return pavedTireImpulse(slipSpeed, across, divisor, invMass, sideMass,
            limit, lateralGrip, peakSlope, slidingFraction, this.road.curve, lockedWheel);
          const gain = 13 * state.load / divisor * dt;
          return frictionImpulse(velocityImpulse(slipSpeed, gain, invMass), dirtLateral, limit, lateralGrip);
        };
        const locked = contactImpulse(-along, alongMass, true);
        const lockDemand = freeOmega - locked.longitudinal * radius / wheelInertia;
        let impulse = locked;
        state.omega = 0;
        if (Math.abs(lockDemand) > brakeDelta) {
          const omega = freeOmega - Math.sign(lockDemand) * brakeDelta;
          impulse = contactImpulse(omega * radius - along, alongMass + radius ** 2 / wheelInertia, false);
          state.omega = omega - impulse.longitudinal * radius / wheelInertia;
        }

        const { longitudinal, lateral: sideways } = impulse;
        const rollingSpeed = along + longitudinal * alongMass;
        state.rollingSpeed = rollingSpeed;
        state.contactForward = forward;
        state.lateralForce = sideways / dt;
        state.longitudinalForce = longitudinal / dt;
        state.slipRatio = (state.omega * radius - rollingSpeed) / Math.max(2.5, Math.abs(rollingSpeed));
        const patchImpulse = {
          x: forward.x * longitudinal + side.x * sideways,
          y: forward.y * longitudinal + side.y * sideways,
          z: forward.z * longitudinal + side.z * sideways,
        };
        state.sideForce = dot(patchImpulse, rightAxis) / dt;
        impulses.push({ point, impulse: patchImpulse });
        state.gripLimit = limit / dt;
        state.lateralGripLimit = state.gripLimit * lateralGrip;
        state.force = Math.hypot(longitudinal, sideways) / dt;
        if (Math.abs(along) > 2.5 && state.gripLimit > 0) {
          const gripUsed = Math.hypot(longitudinal, sideways / lateralGrip) / limit;
          skid = Math.max(skid, clamp((gripUsed - .70) / .30, 0, 1));
        }
      }
      // Local forward is -Z, so forward roll is a negative X rotation.
      state.rotation = (state.rotation - state.omega * dt) % (2 * Math.PI);
    }

    return { impulses, rollTorque, skid };
  }

  applyTires(vehicle, dt, { impulses, rollTorque, skid }) {
    const { chassis } = vehicle;
    if (rollTorque) chassis.addTorque(rollTorque, true);
    for (const { point, impulse } of impulses) chassis.applyImpulseAtPoint(impulse, point, true);
    vehicle.skid += (skid - vehicle.skid) * (1 - Math.exp(-dt * 9));
  }

  applyForces(vehicle, dt, drive, braking, handbrake) {
    const suspension = this.prepareSuspension(vehicle, dt);
    this.applySuspension(vehicle, dt, suspension);
    const tires = this.prepareTires(vehicle, dt, { drive, braking, handbrake }, suspension.contacts);
    this.applyTires(vehicle, dt, tires);
  }
}
