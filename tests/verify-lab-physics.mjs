import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import * as THREE from '../vendor/build/three.module.js';
import { GLTFLoader } from '../vendor/examples/jsm/loaders/GLTFLoader.js';
import { CAR, PhysicsVehicle, RAPIER, createWorld, initPhysics } from '../src/shared/physics.mjs';
import { FULL_ASSIST_PITCH_LIMIT, FULL_ASSIST_ROLL_LIMIT, LAB_DRIFT_SETUP, LAB_VEHICLE_DEFAULTS, LabVehicleDynamics, bodySideslip } from '../src/lab/lab-vehicle-dynamics.mjs';
import { LAB_VEHICLE_MODELS } from '../src/lab/lab-vehicle-models.mjs';
import { LabAerodynamics, aeroDefaults } from '../src/lab/lab-aerodynamics.mjs';
import { prepareLabVehicle, prepareMappedVehicle } from '../src/lab/vehicle-rig.mjs';
import { LabDamper } from '../src/lab/lab-dampers.mjs';
import { LAB_ROADS, lateralTireImpulse, pavedTireImpulse } from '../src/lab/lab-tires.mjs';
import { CabinMotion } from '../src/shared/cabin-motion.mjs';
import { overallGearRatio } from '../src/shared/vehicle-gearing.mjs';
import { createVehicleGeometry, WHEEL_ORDER } from '../core.mjs';
import { ROLLOVER_CURB, ROLLOVER_STATION, rolloverBankGeometry } from '../src/lab/lab-track.mjs';

await initPhysics();
const dt = 1 / 120;

// DrivAer quarter-scale notchback, projected area and coefficients from Varney et al. (2020).
{
  const aero = new LabAerodynamics({ ...CAR, frontArea: .136 });
  const tuning = { ...aeroDefaults, frontLiftCoefficient: .011, rearLiftCoefficient: .084 };
  const loads = [];
  const chassis = {
    translation: () => ({ x: 0, y: 0, z: 0 }), addForce: f => loads.push(f),
    addForceAtPoint: (f, p) => loads.push({ ...f, zAxle: p.z }),
  };
  const run = speed => {
    loads.length = 0;
    aero.configure(tuning);
    aero.apply({ chassis, tuning, velocity: { x: 0, y: 0, z: -speed }, rotation: { x: 0, y: 0, z: 0, w: 1 } });
  };
  run(40);
  assert(Math.abs(loads[0].z - 41.58336) < .0001);
  assert(Math.abs(loads[1].y - 1.46608) < .0001 && loads[1].zAxle < 0);
  assert(Math.abs(loads[2].y - 11.19552) < .0001 && loads[2].zAxle > 0);
  run(20);
  assert(Math.abs(aero.drag * 4 - 41.58336) < .0001);
  tuning.windSpeed = 20;
  run(20);
  assert.equal(aero.drag, 0);
  tuning.windBearing = 90;
  run(0);
  assert(loads[0].x > 0 && Math.abs(loads[0].z) < 1e-8);
  tuning.windSpeed = 0;
  tuning.rearLiftCoefficient = -1;
  run(40);
  assert(loads[2].y < 0);
}

function withCar(tuning, check, { geometry = CAR, useBump = false, useBank = false, useSideCurb = false, groundRadius = 120 } = {}) {
  const world = createWorld();
  const ground = world.createCollider(RAPIER.ColliderDesc.cuboid(groundRadius, .2, groundRadius).setTranslation(0, -.2, 0));
  ground.userData = { surface: 'paved' };
  if (useBump) {
    const profile = [[1.4, .015], [.68, .04], [0, .145], [-.68, .04], [-1.4, .015]];
    const vertices = profile.flatMap(([z, y]) => [-3.2, y, z, 3.2, y, z]);
    const faces = profile.slice(1).flatMap((_, i) => {
      const a = i * 2;
      return [a, a + 1, a + 2, a + 1, a + 3, a + 2];
    });
    const bump = world.createCollider(RAPIER.ColliderDesc.trimesh(new Float32Array(vertices), new Uint32Array(faces)));
    bump.userData = { surface: 'paved' };
  }
  if (useBank) {
    const { vertices, indices } = rolloverBankGeometry();
    const bank = world.createCollider(RAPIER.ColliderDesc.trimesh(vertices, indices).setFriction(.85));
    bank.userData = { surface: 'paved' };
    const { width, height, depth, x, z } = ROLLOVER_CURB;
    world.createCollider(RAPIER.ColliderDesc.cuboid(width / 2, height / 2, depth / 2)
      .setTranslation(x, height / 2, z).setFriction(.85));
  }
  if (useSideCurb) {
    ground.setFriction(.85);
    world.createCollider(RAPIER.ColliderDesc.cuboid(.09, .125, 10)
      .setTranslation(3, .125, 0).setFriction(.85));
  }
  world.step();
  const dynamics = new LabVehicleDynamics(geometry);
  const spawn = useBank ? ROLLOVER_STATION : { x: 0, y: 0, z: useBump ? 5 : 0 };
  const car = new PhysicsVehicle(world, spawn, { dynamics, tuning });
  try {
    for (let i = 0; i < 420; i++) car.step(dt);
    return check(car, dynamics);
  } finally {
    car.dispose();
    world.free();
  }
}

for (const engineMode of ['displacement', 'rated']) {
  withCar({ engineMode, speedLimitKph: 20, drivetrain: 'awd' }, car => {
    const groundKph = () => Math.hypot(car.velocity.x, car.velocity.z) * 3.6;
    for (let i = 0; i < 720; i++) {
      car.step(dt, { gas: true });
      assert(groundKph() <= 20.0001);
    }
    assert(groundKph() > 19, engineMode + ' reaches the selected limit');
    car.setTuning({ speedLimitKph: 40 });
    for (let i = 0; i < 240; i++) car.step(dt, { gas: true });
    assert(groundKph() > 21 && groundKph() <= 40.0001);

    car.setTuning({ speedLimitKph: 700 });
    assert.equal(car.tuning.speedLimitKph, 500);
    car.chassis.setTranslation({ x: 0, y: 50, z: 0 }, true);
    car.setVelocity({ x: 120, y: 4, z: 160 });
    car.step(dt);
    assert(Math.abs(groundKph() - 500) < .001);
    assert(car.velocity.x > 0 && car.velocity.z > 0 && car.velocity.y > 3);
  });
}

const modelLoader = new GLTFLoader();
modelLoader.register(() => ({ name: 'GeometryOnlyTextureStub', loadTexture: () => Promise.resolve(new THREE.Texture()) }));
let mercedesGeometry;
for (const profile of Object.values(LAB_VEHICLE_MODELS)) {
  const bytes = await readFile(new URL(profile.asset, new URL('../', import.meta.url)));
  const { scene } = await modelLoader.parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), '');
  const visual = prepareLabVehicle(scene, profile);
  const { geometry, wheels } = visual;
  const serialized = createVehicleGeometry(geometry);
  assert.deepEqual(createVehicleGeometry(JSON.parse(JSON.stringify(serialized))), serialized, `${profile.name} geometry round trip`);
  assert.deepEqual(serialized.wheels.map(wheel => wheel.id), WHEEL_ORDER);
  assert(serialized.wheels.every(wheel => wheel.archLengths.length > 0));
  assert.equal(serialized.chassisColliders.length, 2);
  assert(geometry.frontArea > 1 && geometry.frontArea < 4, profile.name + ' frontal projection');
  assert(geometry.sideArea > geometry.frontArea, profile.name + ' side projection');
  if (profile === LAB_VEHICLE_MODELS.mercedes300sl) mercedesGeometry = geometry;
  withCar({ rollAssist: 1, mass: 1150 }, (car, dynamics) => {
    assert.equal(car.grounded, 4, profile.name);
    assert(Math.abs(car.chassis.mass() - 1150) < .01);
    for (const [i, wheel] of geometry.wheels.entries()) {
      const anchor = car.controller.wheelChassisConnectionPointCs(i);
      assert(Math.abs(anchor.x - wheels[i].pivot.position.x) < .005);
      assert(Math.abs(anchor.y - (wheel.y ?? 0)) < 1e-6);
      assert(Math.abs(anchor.z - wheels[i].pivot.position.z) < .005);
      assert(Math.abs(car.controller.wheelRadius(i) - (wheel.radius ?? geometry.radius)) < 1e-6);
      assert(dynamics.wheels[i].load > 0);
    }
    for (let i = 0; i < 240; i++) car.step(dt, { gas: true, turn: .25 });
    assert(car.speed > 4 && Math.abs(car.yaw) > .04, profile.name);
  }, { geometry });
}

// Use the imported wheel mapping, since a GLB arrives without a preset or authored limits.
{
  const profile = LAB_VEHICLE_MODELS.mercedes300sl;
  const bytes = await readFile(new URL(profile.asset, new URL('../', import.meta.url)));
  const { scene } = await modelLoader.parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), '');
  const visual = prepareMappedVehicle(scene, profile.wheels.map(name => scene.getObjectByName(name)));
  const { root, geometry } = visual;
  const paint = [];
  scene.traverseVisible(node => {
    if (node.isMesh && node.material.name === '300sl_paintjob') {
      node.material.side = THREE.DoubleSide;
      paint.push(node);
    }
  });
  assert(paint.length > 0, 'Imported Mercedes has a painted body');

  const ray = new THREE.Raycaster(), a = new THREE.Vector3(), b = new THREE.Vector3();
  const direction = new THREE.Vector3();
  function checkClear(wheel, i) {
    const { pivot, spin } = visual.wheels[i];
    pivot.position.y = geometry.originHeight + geometry.wheels[i].y - wheel.length;
    pivot.rotation.y = wheel.steering;
    spin.rotation.x = wheel.rotation;
    root.updateMatrixWorld(true);
    let checked = 0;
    spin.traverseVisible(mesh => {
      if (!mesh.isMesh || mesh.material.name !== '300sl_wheels') return;
      const indices = mesh.geometry.index;
      const count = indices?.count ?? mesh.geometry.attributes.position.count;
      for (let t = 0; t < count; t += 3) {
        for (let j = 0; j < 3; j++) {
          const u = t + j, v = t + (j + 1) % 3;
          mesh.getVertexPosition(indices ? indices.getX(u) : u, a).applyMatrix4(mesh.matrixWorld);
          mesh.getVertexPosition(indices ? indices.getX(v) : v, b).applyMatrix4(mesh.matrixWorld);
          if (Math.max(a.y, b.y) < pivot.position.y + .1) continue;
          direction.subVectors(b, a);
          ray.far = direction.length();
          if (ray.far < 1e-6) continue;
          ray.set(a, direction.normalize());
          assert.equal(ray.intersectObjects(paint, false).length, 0, 'Tyre intersects the Mercedes body at wheel ' + i);
          checked++;
        }
      }
    });
    assert(checked > 0, 'Tested Mercedes tyre triangles');
  }

  withCar({}, (car, dynamics) => {
    assert.equal(car.grounded, 4);
    car.wheelState.forEach(checkClear);
    const speed = 30 / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    dynamics.wheels.forEach((wheel, i) => { wheel.omega = speed / geometry.wheels[i].radius; });
    const peak = car.wheelState.map(wheel => ({ ...wheel }));
    const stopped = new Set();
    for (let frame = 0; frame < 300; frame++) {
      car.step(dt);
      for (const [i, wheel] of car.wheelState.entries()) {
        if (wheel.contact && car.controller.wheelSuspensionLength(i) < wheel.length - .001) stopped.add(i);
        if (wheel.length < peak[i].length) peak[i] = { ...wheel };
      }
    }
    assert(stopped.has(0) && stopped.has(1), 'Both front tyres reach the measured stop on the bump');
    peak.forEach(checkClear);
  }, { geometry, useBump: true });
}

// Check the shaft pickup against known wheel speeds, including mixed tyre sizes.
const speedometerRadii = [.30, .30, .34, .34];
withCar({}, (car, dynamics) => {
  for (const drivetrain of ['fwd', 'rwd', 'awd']) {
    car.setTuning({ drivetrain });
    for (const speed of [-15, 0, 15]) {
      dynamics.wheels.forEach((wheel, i) => { wheel.omega = speed / speedometerRadii[i]; });
      assert(Math.abs(dynamics.speedometerKph() - Math.abs(speed) * 3.6) < 1e-8);
    }
  }
  car.setTuning({ drivetrain: 'rwd' });
  dynamics.wheels.forEach(wheel => { wheel.omega = 0; });
  car.setVelocity({ x: 10, y: 0, z: 0 });
  assert.equal(dynamics.speedometerKph(), 0, 'Sideways motion with locked wheels must not drive the speedometer');
  dynamics.wheels[3].omega = 100;
  assert(Math.abs(dynamics.speedometerKph() - 61.2) < 1e-8, 'One spinning rear wheel contributes half its angular speed');
  car.setTuning({ drivetrain: 'fwd' });
  assert.equal(dynamics.speedometerKph(), 0, 'A non-driven rear wheel must not drive the pickup');
}, { geometry: { ...CAR, wheels: CAR.wheels.map((wheel, i) => ({ ...wheel, radius: speedometerRadii[i] })) } });

// Sustain and recover a powerslide using only the same gas/left/right
// inputs as the keyboard driver, with the normal gearbox and tyre contacts.
function driftTrial(direction) {
  const tuning = { ...LAB_DRIFT_SETUP, mass: 1200, frontWeight: .47, centerHeight: .44,
    grip: 1.1, engineMode: 'rated', peakTorqueNm: 550, peakPowerPs: 480 };
  return withCar(tuning, (car, dynamics) => {
    const motion = new CabinMotion();
    motion.reset(car);
    function advance(gas, turn) {
      const input = { gas, turn, gear: motion.shift.gear, driveScale: motion.shift.driveScale };
      const event = car.step(dt, input);
      motion.step(dt, car, input, event);
    }
    const clamp = (v, low, high) => Math.max(low, Math.min(high, v));
    for (let i = 0; i < 1200 && car.speed < 11; i++) advance(true, 0);
    assert(car.speed >= 11);
    let previous = 0, held = 0, longest = 0, samples = 0, sum = 0;
    for (let tick = 0; tick < 1020; tick++) {
      const beta = bodySideslip(car);
      assert.notEqual(beta, null);
      const angle = direction * beta * 180 / Math.PI;
      const yawRate = direction * car.chassis.angvel().y;
      const speed = Math.hypot(car.speed, car.sideSpeed);
      let steerKey = 1, gas = true;
      if (tick >= 48) {
        const target = tick < 780 ? 25 : 0;
        const angleRate = clamp((angle - previous) / dt, -140, 140);
        const turn = clamp(.018 * (target - angle) - .05 * yawRate - angle / 46 - .004 * angleRate, -1, 1);
        const keyTarget = Math.sign(turn) * Math.abs(turn) ** (1 / 1.2);
        const current = direction * car.steeringInput;
        steerKey = keyTarget > 0 && current < keyTarget ? 1 : keyTarget < 0 && current > keyTarget ? -1 : 0;
        const throttle = clamp(.70 + .02 * (15 - speed) + .015 * (target - angle), .05, 1);
        gas = tick < 780 && (tick % 18) / 18 < throttle;
        previous = angle;
      }
      if (tick > 90 && tick < 780 && angle > 12 && angle < 55 && yawRate > 0 &&
          direction * car.steer < -.02 && speed > 5 && car.grounded >= 3) {
        assert(dynamics.wheels.filter(wheel => Number.isFinite(wheel.slipAngle)).length >= 3);
        longest = Math.max(longest, ++held);
        sum += angle;
        samples++;
      } else {
        held = 0;
      }
      advance(gas, direction * steerKey);
    }
    assert(longest * dt > 3.5, 'Drift must be sustained on countersteer');
    assert(sum / samples > 20 && sum / samples < 35);
    const recovered = bodySideslip(car);
    assert(car.speed > 3 && recovered !== null && Math.abs(recovered) < 5 * Math.PI / 180, 'Must recover while still rolling');
    return { seconds: (longest * dt).toFixed(2), meanDegrees: (sum / samples).toFixed(1) };
  }, { geometry: mercedesGeometry, groundRadius: 350 });
}
console.log('Countersteered drift in both directions', driftTrial(1), driftTrial(-1));

const highPowerRwd = { ...LAB_DRIFT_SETUP, mass: 1200, frontWeight: .47, centerHeight: .44,
  grip: 1.35, engineMode: 'rated', peakTorqueNm: 3000, peakPowerPs: 2700 };
for (const turn of [-1, 1]) {
  withCar(highPowerRwd, (car, dynamics) => {
    const motion = new CabinMotion();
    motion.reset(car);
    let broadsideTicks = 0;
    for (let i = 0; i < 660; i++) {
      const input = { gas: true, turn: i >= 240 ? turn : 0, gear: motion.shift.gear, driveScale: motion.shift.driveScale };
      const event = car.step(dt, input);
      motion.step(dt, car, input, event);
      assert.equal(dynamics.brakePressure, 0, 'Holding W must never apply the service brake in a forward powerslide');
      assert(motion.shift.gear >= 0 && motion.shift.toGear >= 0);
      if (car.speed < -1 && Math.abs(car.sideSpeed) > 5) {
        assert(Math.abs(bodySideslip(car)) > Math.PI / 2);
        assert(motion.pedals.gas > .99 && motion.pedals.brake < .01);
        for (const wheel of dynamics.wheels.slice(2)) {
          assert(wheel.omega > 0 && wheel.slipRatio > 1, 'Both powered tyres must keep spinning forward past 90° of yaw');
        }
        broadsideTicks++;
      }
      if (i === 599) {
        const rpm = dynamics.wheels.slice(2).map(wheel => Math.round(wheel.omega * 30 / Math.PI));
        console.log('3000 N·m / 2700 PS, turn', turn, 'at 5 s: rear wheel RPM', rpm);
      }
      if (i >= 599 && broadsideTicks * dt > .3 && Math.hypot(car.speed, car.sideSpeed) > 1) break;
    }
    assert(broadsideTicks * dt > .3, 'Run must exercise a slide beyond 90°');
    assert(motion.shift.gear >= 2);
    assert(Math.hypot(car.speed, car.sideSpeed) > .6, 'Press S while still moving above the reverse threshold');
    car.step(dt, { brake: true });
    assert(dynamics.brakePressure > 0 && dynamics.driveDirection === 1, 'S brakes until ground speed is low');
  }, { geometry: mercedesGeometry, groundRadius: 350 });
}

// Reproduce the powered spin with the user's TCS target and locked rear axle.
// The contact velocity crosses sideways and then points back into the selected gear.
const tcsSpinSetup = { ...highPowerRwd, tractionControl: true, targetSlip: .60, rearDiffLockPct: 100,
  rearPeakSlipDeg: 20, rearSlideGripPct: 85, steering: 1.35, highSpeedSteering: 1.8,
  brake: 1.55, rollAssist: .2, damperProfile: 'adaptive', frontSpring: 65, rearSpring: 60,
  compression: 600, rebound: 1900, frontAntiRoll: 20, rearAntiRoll: 20 };
for (const turn of [-1, 1]) {
  withCar(tcsSpinSetup, (car, dynamics) => {
    const motion = new CabinMotion();
    motion.reset(car);
    let maxAngle = 0, torqueLimited = false;
    for (let tick = 0; tick < 1440; tick++) {
      // Start a spin at turn-in to exercise TCS through the full range of headings.
      if (tick === 240) car.chassis.setAngvel({ ...car.chassis.angvel(), y: turn * 4 }, true);
      const input = { gas: true, turn: tick >= 240 ? turn : 0, gear: motion.shift.gear, driveScale: motion.shift.driveScale };
      const event = car.step(dt, input);
      motion.step(dt, car, input, event);
      if (tick < 240) continue;
      const angle = Math.abs(bodySideslip(car) ?? 0);
      maxAngle = Math.max(maxAngle, angle);
      assert.equal(dynamics.brakePressure, 0);
      assert(dynamics.wheels.slice(2).every(w => w.omega > 0), 'A powered slide must keep both rear wheels spinning in this setup');
      if (angle > Math.PI / 2 && car.audioDriveForce < .8 * car.audioAvailableForce * input.driveScale) torqueLimited = true;
    }
    assert(maxAngle > 170 * Math.PI / 180 && torqueLimited, 'Full spin must exercise the active TCS torque limit');
  }, { geometry: mercedesGeometry, groundRadius: 350 });
}

// With no road reaction, an unloaded axle approaches the crank limiter
// from below even when one tick of uncapped torque could overshoot it.
withCar(highPowerRwd, (car, dynamics) => {
  car.chassis.setTranslation({ x: 0, y: 20, z: 0 }, true);
  for (let tick = 0; tick < 60; tick++) {
    car.step(dt, { gear: 1, gas: true });
    assert.equal(car.grounded, 0);
    const rpm = dynamics.drivenShaftSpeed() * overallGearRatio(1) * 30 / Math.PI;
    assert(rpm <= 6500.01);
    if (tick > 20) assert(rpm > 6499);
  }
});

for (const [speed, sideSpeed, grounded] of [[0, 0, 4], [.1, .1, 4], [-5, 1, 4], [12, 4, 0]]) {
  assert.equal(bodySideslip({ speed, sideSpeed, grounded }), null);
}

// Reproduce the 6 L, high-CG Mercedes setup that lifted its tail on level ground.
const mercedesTuning = {
  mass: 1200, frontWeight: .65, centerHeight: .81, engineLiters: 6, drive: 1.65,
  brake: 1.55, grip: 1.35, rollAssist: 0, damperProfile: 'adaptive',
  frontSpring: 47, rearSpring: 45, compression: 1700, rebound: 3600,
  frontAntiRoll: 20, rearAntiRoll: 20, steering: 1.35, steeringSpeedReduction: 1.65,
};

function startRolling(car, dynamics, speed) {
  car.setVelocity({ x: 0, y: 0, z: -speed });
  dynamics.wheels.forEach((wheel, i) => { wheel.omega = speed / car.geometry.wheels[i].radius; });
}

function verifyReverse(drivetrain, initialKph) {
  return withCar({ ...mercedesTuning, drivetrain }, (car, dynamics) => {
    const [, , left, right] = car.geometry.wheels;
    const anchor = new THREE.Vector3((left.x + right.x) / 2, (left.y + right.y) / 2, (left.z + right.z) / 2);
    const point = new THREE.Vector3();
    const rearHeight = () => car.y + point.copy(anchor).applyQuaternion(car.rotation).y;
    const rearLoad = () => dynamics.wheels[2].load + dynamics.wheels[3].load;
    const restHeight = rearHeight(), restLoad = rearLoad();
    startRolling(car, dynamics, initialKph / 3.6);
    let peakRise = 0, minLoad = restLoad;
    for (let i = 0; i < 1800; i++) {
      car.step(dt, { brake: true });
      assert.equal(car.grounded, 4, 'Held reverse must keep contact throughout the manoeuvre');
      minLoad = Math.min(minLoad, rearLoad());
      peakRise = Math.max(peakRise, rearHeight() - restHeight);
    }
    assert(peakRise > .003 && peakRise < .06 && minLoad > 0 && minLoad < restLoad * .94);
    assert(car.speed < -4 && car.speed > -6.1, 'The car must actually reverse');
    assert(Math.abs(rearHeight() - restHeight) < .002 && Math.abs(rearLoad() - restLoad) < 120,
      'At steady speed the body and axle load must recover even with reverse still held');
    return peakRise;
  }, { geometry: mercedesGeometry });
}

const reverseRise = verifyReverse('fwd', 0);
verifyReverse('rwd', 0);
verifyReverse('awd', 0);
const brakeToReverseRise = verifyReverse('fwd', 30);

function verifyCorner(direction, speedKph) {
  return withCar(mercedesTuning, (car, dynamics) => {
    const [fl, fr, rl, rr] = car.geometry.wheels;
    const track = (fr.x - fl.x + rr.x - rl.x) / 2;
    const rightMinusLeft = () => dynamics.wheels[1].load + dynamics.wheels[3].load
      - dynamics.wheels[0].load - dynamics.wheels[2].load;
    const staticDifference = rightMinusLeft(), restRoll = car.roll;
    startRolling(car, dynamics, speedKph / 3.6);
    let measured = 0, expected = 0, outwardLean = 0;
    for (let i = 0; i < 270; i++) {
      const before = car.velocity;
      car.step(dt, { turn: direction * .36 });
      assert.equal(car.grounded, 4);
      outwardLean = Math.max(outwardLean, -direction * (car.roll - restRoll));
      if (i < 150) continue; // exclude the transient roll on corner entry
      const lateral = ((car.velocity.x - before.x) * Math.cos(car.yaw)
        - (car.velocity.z - before.z) * Math.sin(car.yaw)) / dt;
      // The outside gains the load that the inside loses: difference = 2*m*a*h/t.
      expected += -2 * car.tuning.mass * lateral * car.tuning.centerHeight / track;
      measured += rightMinusLeft() - staticDifference;
    }
    assert(outwardLean > .01 && direction * measured > 0 && direction * expected > 0);
    assert(Math.abs(measured / expected - 1) < .15, 'Axle loads should follow lateral acceleration');
    for (let i = 0; i < 360; i++) car.step(dt);
    assert(Math.abs(car.roll - restRoll) < .002 && Math.abs(rightMinusLeft() - staticDifference) < 100,
      'Springs and dampers should settle after steering is released');
    return outwardLean * 180 / Math.PI;
  }, { geometry: mercedesGeometry });
}

const leftLean = verifyCorner(1, 45), rightLean = verifyCorner(-1, 45);
assert(Math.abs(leftLean - rightLean) < .05);
verifyCorner(-1, -17);

// Unlike a coasting steering pulse, a held accelerator keeps driving the
// contact patches along the steered front wheels throughout the turn.
function poweredLock(tuning, startKph, direction, steerBeforeLaunch) {
  return withCar({ ...mercedesTuning, ...tuning }, (car, dynamics) => {
    if (steerBeforeLaunch) {
      for (let i = 0; i < 60; i++) car.step(dt, { turn: direction });
      assert(Math.abs(car.steer) > .7, 'Keep the full steering rack available at walking speed');
    }
    startRolling(car, dynamics, startKph / 3.6);
    const cabin = new CabinMotion();
    cabin.reset(car);
    let peakRoll = 0, headingChange = 0;
    for (let i = 0; i < 840; i++) {
      const yaw = car.yaw;
      const input = { gas: true, turn: direction, driveScale: cabin.shift.driveScale };
      const event = car.step(dt, input);
      cabin.step(dt, car, input, event);
      headingChange += Math.atan2(Math.sin(car.yaw - yaw), Math.cos(car.yaw - yaw));
      peakRoll = Math.max(peakRoll, Math.abs(car.roll));
      assert(car.grounded >= 3 && car.upY > .96,
        `Powered turn: ${car.tuning.drivetrain}, ${i} ticks, ${car.grounded} contacts, roll ${car.roll}, x ${car.x}, z ${car.z}`);
    }
    assert(direction * headingChange > .7 && car.distance > 10, 'Must drive through the turn');
    return peakRoll * 180 / Math.PI;
  }, { geometry: mercedesGeometry, groundRadius: 300 });
}

const roadEngine = { engineLiters: 1.6, drive: 1.1, highSpeedSteering: 1.8 };
const poweredLeft = poweredLock(roadEngine, 25, 1, true);
const poweredRight = poweredLock(roadEngine, 25, -1, true);
assert(Math.abs(poweredLeft - poweredRight) < .1);
poweredLock({ ...roadEngine, centerHeight: .44, frontWeight: .60, rollAssist: .15 }, 12, -1, false);
for (const drivetrain of ['fwd', 'rwd', 'awd']) poweredLock({ drivetrain }, 0, 1, true);

withCar(mercedesTuning, car => {
  const parkingLock = car.steeringLimit();
  car.setVelocity({ x: 0, y: 0, z: -25 / 3.6 });
  const automatic = car.steeringLimit(), gentle = car.steeringAngle(.1);
  car.setTuning({ steeringSpeedReduction: 0 });
  assert(automatic < car.steeringLimit() && car.steeringLimit() === parkingLock);
  car.setTuning({ steeringSpeedReduction: mercedesTuning.steeringSpeedReduction, grip: .55 });
  assert(car.steeringLimit() > automatic && Math.abs(car.steeringAngle(.1) - gentle) < 1e-8,
    'Low-grip tyres should be able to slide, and small steering commands must track the original rack');
}, { geometry: mercedesGeometry });

function measureStatic(mass) {
  return withCar({ mass }, (car, dynamics) => {
    assert.equal(car.grounded, 4);
    assert(Math.abs(car.chassis.mass() - mass) < .01);
    const [left, right, rearLeft, rearRight] = dynamics.wheels.map(wheel => wheel.load);
    const weight = mass * 9.81;
    assert(Math.abs(left + right + rearLeft + rearRight - weight) < weight * .02);
    assert(Math.abs((left + right) / weight - car.tuning.frontWeight) < .01);
    const sag = CAR.restLength - car.wheelState[0].length;
    // The dampers sample velocity before Rapier applies the next gravity step.
    assert(Math.abs(sag - left / (car.tuning.frontSpring * 1000)) < .004);
    return sag;
  });
}

const lightSag = measureStatic(950);
const heavySag = measureStatic(1650);
assert(heavySag > lightSag + .05);

withCar({ mass: 6000 }, car => {
  for (const [requested, expected] of [[6000, 6000], [6500, 6000], [4250, 4250]]) {
    car.setTuning({ mass: requested });
    assert.equal(car.tuning.mass, expected);
    assert(Math.abs(car.chassis.mass() - expected) < .01);
  }
});

function reboundAfterDrop(compression, rebound) {
  return withCar({ compression, rebound }, car => {
    const start = car.chassis.translation();
    car.chassis.setTranslation({ ...start, y: start.y + .13 }, true);
    let oscillation = 0;
    for (let i = 0; i < 150; i++) {
      car.step(dt);
      if (i > 65) oscillation = Math.max(oscillation, Math.abs(car.y - start.y));
    }
    return oscillation;
  });
}

assert(reboundAfterDrop(3200, 3500) < reboundAfterDrop(600, 800) * .35);

const damping = { compression: 1200, rebound: 2000 };
const damper = new LabDamper();
assert.equal(damper.force(.10, 0, damping, dt), 120);
assert.equal(damper.force(-.10, 0, damping, dt), -200);
damper.select('digressive');
assert.equal(damper.force(.10, 0, damping, dt), 120);
assert(damper.force(.60, 0, damping, dt) < 720 * .6);
assert(Math.abs(damper.force(-.60, 0, damping, dt)) < 1200 * .7);

function frequencyDamping(hertz) {
  damper.select('frequency');
  damper.reset();
  let energy = 0, squaredSpeed = 0;
  for (let frame = 0; frame < 480; frame++) {
    const speed = .18 * Math.sin(2 * Math.PI * hertz * frame * dt);
    const force = damper.force(speed, 0, damping, dt);
    assert(force * speed >= 0);
    if (frame > 120) {
      energy += force * speed;
      squaredSpeed += speed * speed;
    }
  }
  return energy / squaredSpeed;
}

const slowStrokeDamping = frequencyDamping(1);
const fastStrokeDamping = frequencyDamping(10);
assert(fastStrokeDamping < slowStrokeDamping * .65);

damper.select('adaptive');
function adaptiveForce(speed, bodySpeed) {
  damper.reset();
  let force;
  for (let i = 0; i < 40; i++) force = damper.force(speed, bodySpeed, damping, dt);
  assert(force * speed >= 0);
  return force;
}
assert(adaptiveForce(.25, -.25) > adaptiveForce(.25, .25) * 3);
assert(Math.abs(adaptiveForce(-.25, .25)) > Math.abs(adaptiveForce(-.25, -.25)) * 3);
assert.equal(Math.abs(damper.force(0, -.5, damping, dt)), 0);

function bumpResponse(tuning = {}) {
  return withCar(tuning, (car, dynamics) => {
    const atRest = car.y;
    const atRestPitch = car.pitch;
    const speed = 30 / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    dynamics.wheels.forEach(wheel => { wheel.omega = speed / CAR.radius; });
    const samples = [];
    const pitch = [];
    let peakDamper = 0;
    const rearAxle = Math.max(...CAR.wheels.map(wheel => wheel.z));
    for (let i = 0; i < 420; i++) {
      car.step(dt);
      for (const wheel of dynamics.wheels) {
        assert(Number.isFinite(wheel.damperForce) && wheel.load >= 0);
        peakDamper = Math.max(peakDamper, Math.abs(wheel.damperForce));
      }
      if (car.z + rearAxle < -1.4) {
        samples.push(car.y - atRest);
        pitch.push((car.pitch - atRestPitch) * 180 / Math.PI);
      }
    }
    const peak = (start, end, compare, series = samples) =>
      compare(...series.slice(Math.ceil(start / dt), Math.ceil(end / dt)));
    return {
      compression: -peak(.10, .38, Math.min),
      firstRebound: peak(.40, .68, Math.max),
      secondCompression: -peak(.70, .98, Math.min),
      secondRebound: peak(1.0, 1.30, Math.max),
      firstPitch: peak(.15, .40, Math.max, pitch),
      secondPitch: peak(.83, 1.13, Math.max, pitch),
      peakDamper,
      lateMotion: Math.max(...samples.slice(Math.ceil(.46 / dt)).map(Math.abs)),
      remainingMotion: Math.max(...samples.slice(Math.ceil(2 / dt)).map(Math.abs)),
    };
  }, { useBump: true });
}

const oldBump = bumpResponse({ frontSpring: 35, rearSpring: 30, compression: 1800, rebound: 2600 });
const bump = bumpResponse();
assert(bump.compression > .015 && bump.firstRebound > oldBump.firstRebound * 1.5);
assert(bump.secondCompression > .004 && bump.secondCompression < bump.compression);
assert(bump.secondRebound > .002 && bump.secondRebound < bump.firstRebound);
assert(bump.firstPitch > oldBump.firstPitch && bump.secondPitch > .15 && bump.secondPitch < bump.firstPitch);
assert(bump.remainingMotion < .0025);
const digressiveBump = bumpResponse({ damperProfile: 'digressive' });
const frequencyBump = bumpResponse({ damperProfile: 'frequency' });
const adaptiveBump = bumpResponse({ damperProfile: 'adaptive' });
assert(digressiveBump.peakDamper < bump.peakDamper * .65);
assert(frequencyBump.peakDamper < bump.peakDamper * .8);
assert(adaptiveBump.lateMotion < bump.lateMotion * .55);

function brakingDistance(grip) {
  return withCar({ grip }, (car, dynamics) => {
    car.setVelocity({ x: 0, y: 0, z: -18 });
    dynamics.wheels.forEach(wheel => { wheel.omega = 18 / CAR.radius; });
    const startZ = car.z;
    let peakFrontLoad = 0;
    for (let i = 0; i < 700 && car.speed > .7; i++) {
      car.step(dt, { brake: true });
      peakFrontLoad = Math.max(peakFrontLoad, dynamics.wheels[0].load);
      for (const wheel of dynamics.wheels) assert(wheel.force <= wheel.gripLimit + .001);
    }
    assert(car.speed <= .7);
    assert(peakFrontLoad > 4400, 'Braking must transfer load onto the front axle');
    return Math.abs(car.z - startZ);
  });
}

const dryStop = brakingDistance(.98);
const lowGripStop = brakingDistance(.50);
assert(lowGripStop > dryStop * 1.5);

// Compare the implicit step with the published steady-state dry-road curve.
// Include wheel inertia in the initial speed so that the specified slip is
// reached at the end of the step, in forward and reverse.
const tireSlope = Math.tan(6 * Math.PI / 180);
for (const k of [-1, -.18, -.02, 0, .02, .18, 1, 2]) {
  const x = 10 * Math.min(1, Math.abs(k));
  const dryForce = Math.sign(k) * Math.sin(1.9 * Math.atan(x - .97 * (x - Math.atan(x))));
  const limit = 32, inverseMass = .09, speedScale = 18;
  const expected = dryForce * limit;
  const step = pavedTireImpulse(k * speedScale + expected * inverseMass, 0, speedScale,
    inverseMass, .002, limit, .9, tireSlope, .85, LAB_ROADS.dry.curve);
  assert(Math.abs(step.longitudinal - expected) < .015 && step.lateral === 0);
}

// At low combined slip a rolling tyre approaches the two independent pure-slip
// tangents. As its sticking region vanishes, its force rotates toward sliding friction.
for (const peakDegrees of [4, 20]) {
  const slope = Math.tan(peakDegrees * Math.PI / 180);
  for (const load of [1300, 4000]) {
    const limit = 1.35 * load * dt, speed = 15, lateralGrip = .9;
    const impulse = (x, y, massX = 0, massY = 0) => pavedTireImpulse(x, y, speed, massX, massY,
      limit, lateralGrip, slope, .85, LAB_ROADS.dry.curve);
    const x = .0001 * speed, y = 2 * x;
    const rolling = impulse(x, y);
    assert(Math.abs(rolling.longitudinal / impulse(x, 0).longitudinal - 1) < .01);
    assert(Math.abs(rolling.lateral / impulse(0, y).lateral - 1) < .01);
    const heading = j => Math.atan2(-j.lateral, j.longitudinal);
    const slidingHeading = Math.atan2(y, x);
    const partial = impulse(x * 300, y * 300);
    assert((heading(partial) - heading(rolling)) * (slidingHeading - heading(partial)) > 0);
    assert(Math.abs(heading(impulse(x * 3000, y * 3000)) - slidingHeading) < 1e-6);

    // With finite wheel and chassis inertia the same end slip gives the same force.
    const step = impulse(x * 300 + .09 * partial.longitudinal, y * 300 - .002 * partial.lateral, .09, .002);
    assert(Math.hypot(step.longitudinal - partial.longitudinal, step.lateral - partial.lateral) < limit * 1e-5);
    assert(Math.hypot(step.longitudinal, step.lateral / lateralGrip) <= limit);
  }
}

// A locked tyre dragged diagonally at walking pace still opposes the sliding
// direction when the 2.5 m/s speed floor would otherwise imply partial adhesion.
const creepingLock = pavedTireImpulse(-.06, .06, 2.5, 0, 0, 30, 1, Math.tan(20 * Math.PI / 180),
  .85, LAB_ROADS.dry.curve, true);
assert(creepingLock.longitudinal < 0 && Math.abs(creepingLock.longitudinal - creepingLock.lateral) < 1e-6);

// Independent bench reference: Svendenius, Tire Modeling and Friction Estimation,
// figs. 5.4 and 5.7 (https://lucris.lub.lu.se/ws/files/4401399/27004.pdf#page=41).
// Approximate pure-slip peaks of 5.4 kN and measured initial slopes of 1.4 kN/%
// and 1.3 kN/degree define this reference tyre. Compare the separate combined-slip
// measurements at |Fx| = 2 kN, allowing for graph reading and test asymmetry.
const referencePeak = 5400;
const stiffnessB = 140000 / (referencePeak * 1.9);
const referenceCurve = LAB_ROADS.dry.curve.map((_, i, table) => {
  const x = stiffnessB * i / (table.length - 1);
  return Math.sin(1.9 * Math.atan(x - .97 * (x - Math.atan(x))));
});
const referenceSlope = 2 * referencePeak / (1300 * 180 / Math.PI);
for (const [degrees, measuredSideForce] of [[2, 2550], [4, 4000]]) {
  const sideSlip = Math.tan(degrees * Math.PI / 180);
  let low = 0, high = .1, step;
  for (let i = 0; i < 20; i++) {
    const slip = (low + high) / 2;
    step = pavedTireImpulse(slip, sideSlip, 1, 0, 0, referencePeak * dt, 1, referenceSlope, .85, referenceCurve);
    if (step.longitudinal / dt < 2000) low = slip;
    else high = slip;
  }
  assert(Math.abs(step.longitudinal / dt - 2000) < 1);
  assert(Math.abs(-step.lateral / dt - measuredSideForce) < 300);
}

// At full sliding the force opposes the tread's motion against the road.
// Exercise locked wheels, driven wheelspin and their reverse/left/right mirrors.
for (const { curve } of Object.values(LAB_ROADS)) {
  for (const slipRatio of [-2, -1, 1, 2]) {
    for (const degrees of [-60, -45, -30, 30, 45, 60]) {
      const along = 16, across = along * Math.tan(degrees * Math.PI / 180);
      const slipSpeed = slipRatio * along, limit = 32, lateralGrip = .9;
      const alongInvMass = slipRatio === -1 ? .001 : .09, sideInvMass = .002;
      const step = pavedTireImpulse(slipSpeed, across, along, alongInvMass, sideInvMass,
        limit, lateralGrip, tireSlope, .85, curve);
      const vx = step.longitudinal * alongInvMass - slipSpeed;
      const vy = across + step.lateral * sideInvMass;
      assert(step.longitudinal * vx + step.lateral * vy < 0);
      const forceAngle = Math.atan2(Math.abs(step.lateral), Math.abs(step.longitudinal));
      const slipAngle = Math.atan2(Math.abs(vy), Math.abs(vx));
      assert(Math.abs(forceAngle - slipAngle) < .001);
      const magnitude = Math.hypot(step.longitudinal, step.lateral / lateralGrip);
      assert(magnitude > .5 * limit && magnitude <= limit);
    }
  }
}

// At a specified end-of-step slip, the peak follows the angle control and
// the fully sliding force follows the independent grip fraction.
for (const degrees of [4, 8, 20]) {
  const slope = Math.tan(degrees * Math.PI / 180);
  for (const grip of [.30, .70, 1]) {
    for (const ratio of [-8, -1, 0, .5, 1, 8]) {
      const x = Math.abs(ratio);
      const fraction = x <= 1 ? x * (2 - x) : grip + (1 - grip) / (1 + (x - 1) ** 2);
      const expected = -Math.sign(ratio) * fraction * 30;
      const initial = ratio * 15 * slope - expected * .002;
      assert(Math.abs(lateralTireImpulse(initial, 15, slope, grip, 30, .002) - expected) < .003);
      const paved = pavedTireImpulse(0, initial, 15, .09, .002, 30, 1, slope, grip, LAB_ROADS.dry.curve);
      assert(paved.longitudinal === 0 && Math.abs(paved.lateral - expected) < .003);
    }
  }
}

const roadBraking = {};
for (const roadCondition of Object.keys(LAB_ROADS)) {
  roadBraking[roadCondition] = withCar({ roadCondition }, (car, dynamics) => {
    const speed = 80 / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    for (const wheel of dynamics.wheels) wheel.omega = speed / CAR.radius;
    const start = car.z;
    let lowestSlip = 0;
    for (let i = 0; i < 7200 && car.speed > 5 / 3.6; i++) {
      car.step(dt, { brake: true });
      for (const wheel of dynamics.wheels) {
        assert(Number.isFinite(wheel.slipRatio) && wheel.force <= wheel.gripLimit + .001);
        lowestSlip = Math.min(lowestSlip, wheel.slipRatio);
      }
    }
    assert(car.speed <= 5 / 3.6 && car.grounded === 4);
    assert(lowestSlip < -.05, 'Wheel telemetry must register braking slip');
    if (roadCondition === 'ice') assert(lowestSlip <= -.99, 'Locked wheel on ice');
    return Math.abs(car.z - start);
  }, { groundRadius: 600 });
}
assert(roadBraking.dry < roadBraking.wet && roadBraking.wet < roadBraking.snow && roadBraking.snow < roadBraking.ice);

function accelerationWithEngine(engineLiters, drivetrain = 'fwd', initialKph = 50, tuning = {}) {
  return withCar({ engineLiters, drivetrain, ...tuning }, (car, dynamics) => {
    const speed = initialKph / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    for (const wheel of dynamics.wheels) wheel.omega = speed / CAR.radius;
    car.step(dt, { gas: true });
    const driveForce = car.audioDriveForce;
    for (let i = 1; i < 120; i++) {
      car.step(dt, { gas: true });
      for (const wheel of dynamics.wheels) assert(wheel.force <= wheel.gripLimit + .001);
    }
    return { driveForce, speed: car.speed * 3.6 };
  });
}

const stockEngine = accelerationWithEngine(1.5);
const largerEngine = accelerationWithEngine(3);
const maxEngine = accelerationWithEngine(6);
assert(Math.abs(largerEngine.driveForce / stockEngine.driveForce - 2) < .001);
assert(Math.abs(maxEngine.driveForce / stockEngine.driveForce - 4) < .001);
assert(largerEngine.speed > stockEngine.speed + 2);
assert(maxEngine.speed > stockEngine.speed + 2);

const ratedRun = (initialKph, peakTorqueNm, peakPowerPs) =>
  accelerationWithEngine(1.5, 'awd', initialKph, { engineMode: 'rated', peakTorqueNm, peakPowerPs });
const lowTorque = ratedRun(0, 70, 150), highTorque = ratedRun(0, 140, 150);
assert(Math.abs(highTorque.driveForce / lowTorque.driveForce - 2) < .001);
assert(highTorque.speed > lowTorque.speed + 3);
const lowPower = ratedRun(100, 300, 90), highPower = ratedRun(100, 300, 180);
assert(Math.abs(highPower.driveForce / lowPower.driveForce - 2) < .001);
assert(highPower.speed > lowPower.speed + 3);
assert(Math.abs(lowPower.driveForce * (100 / 3.6) - 90 * 735.49875 * .90) < 1);

withCar({ engineMode: 'rated', peakTorqueNm: 140, peakPowerPs: 105 }, (car, dynamics) => {
  const launchForce = dynamics.engineForce(1, car.tuning, 0, 1);
  car.setTuning({ engineLiters: 6, drive: 1.65 });
  assert.equal(dynamics.engineForce(1, car.tuning, 0, 1), launchForce);
  assert(dynamics.engineForce(-1, car.tuning, 0, -1) < 0);
  assert.equal(dynamics.engineForce(0, car.tuning, 0, 1), 0);
  for (const wheel of dynamics.wheels) wheel.omega = 60;
  assert.equal(dynamics.engineForce(1, car.tuning, 15, 1), 0, 'First gear reaches the rev limiter');
  assert(dynamics.engineForce(1, car.tuning, 15, 2) > 0, 'Second gear transmits torque at the same wheel speed');
});

const launch = Object.fromEntries(['fwd', 'rwd', 'awd']
  .map(drivetrain => [drivetrain, accelerationWithEngine(3, drivetrain, 0).speed]));
assert(launch.fwd > 10 && launch.rwd > 10);
assert(launch.awd > Math.max(launch.fwd, launch.rwd) + 5);

// Exercise the same engine, driven wheels and shift timing as the driving lab.
function measureLaunchSlip(drivetrain, targetSlip, reverse = false) {
  const tuning = {
    mass: 1200, frontWeight: .47, centerHeight: .44, grip: 1.35, drivetrain,
    engineMode: 'rated', peakTorqueNm: 2500, peakPowerPs: 1000,
    tractionControl: targetSlip !== null, targetSlip: targetSlip ?? .12,
    roadCondition: reverse ? 'ice' : 'dry',
  };
  return withCar(tuning, (car, dynamics) => {
    const cabin = new CabinMotion();
    cabin.reset(car);
    let slipSum = 0;
    for (let i = 0; i < 120; i++) {
      const input = { gas: !reverse, brake: reverse, gear: cabin.shift.gear, driveScale: cabin.shift.driveScale };
      const event = car.step(dt, input);
      cabin.step(dt, car, input, event);
      const drivenSlip = dynamics.wheels.filter((wheel, j) => dynamics.driveShares[j] && wheel.load > 0)
        .map(wheel => (reverse ? -1 : 1) * wheel.slipRatio);
      slipSum += Math.max(0, ...drivenSlip);
    }
    assert((reverse ? -1 : 1) * car.speed > .3, 'Traction control must still let the car launch');
    return slipSum / 120;
  }, { geometry: mercedesGeometry });
}

for (const drivetrain of ['fwd', 'rwd', 'awd']) {
  const off = measureLaunchSlip(drivetrain, null);
  const tight = measureLaunchSlip(drivetrain, .02);
  const normal = measureLaunchSlip(drivetrain, .12);
  const loose = measureLaunchSlip(drivetrain, .35);
  assert(tight > 0 && tight < .025 && normal > .06 && normal < .15);
  assert(loose > .25 && loose < .38 && off > loose * 2);
}
assert(measureLaunchSlip('rwd', .12, true) < .16 && measureLaunchSlip('rwd', null, true) > 1);

withCar({}, (car, dynamics) => {
  const assertSpeeds = (actual, expected) => {
    actual.forEach((value, i) => assert(Math.abs(value - expected[i]) < 1e-6));
  };
  car.chassis.setTranslation({ x: car.x, y: 4, z: car.z }, true);

  function pulse(drivetrain, initial, input = { gas: true }) {
    car.setTuning({ drivetrain });
    dynamics.wheels.forEach((wheel, i) => { wheel.omega = initial[i]; });
    car.step(dt, input);
    assert.equal(car.grounded, 0);
    return dynamics.wheels.map((wheel, i) => wheel.omega - initial[i]);
  }

  const stopped = [0, 0, 0, 0];
  const fwd = pulse('fwd', stopped), input = fwd[0];
  assert(input > 0);
  assertSpeeds(fwd, [input, input, 0, 0]);
  assertSpeeds(pulse('rwd', stopped), [0, 0, input, input]);
  assertSpeeds(pulse('awd', stopped), [input / 2, input / 2, input / 2, input / 2]);
  car.setTuning({ tractionControl: true });
  assertSpeeds(pulse('awd', stopped), [input / 2, input / 2, input / 2, input / 2]);
  car.setTuning({ tractionControl: false });
  assert(pulse('rwd', stopped, { brake: true })[2] < 0);

  // One fast wheel and one stopped wheel still receive equal shaft torque.
  assertSpeeds(pulse('fwd', [240, 0, 0, 0]), fwd);
  assertSpeeds(pulse('fwd', [300, 160, 0, 0]), stopped);
  const unequal = [0, 0, 16, 10];
  const open = pulse('rwd', unequal);
  car.setTuning({ rearDiffLockPct: 65 });
  const locked = pulse('rwd', unequal);
  assert(locked[2] < open[2] && locked[3] > open[3]);
  assert(Math.abs(locked[2] + locked[3] - open[2] - open[3]) < 1e-6);
  assertSpeeds(pulse('fwd', unequal), fwd);
  assertSpeeds(pulse('rwd', unequal, {}), stopped);
});

withCar({}, (car, dynamics) => {
  for (let i = 0; i < 270; i++) {
    car.step(dt, { gas: true, turn: .18 });
    for (const wheel of dynamics.wheels) assert(wheel.force <= wheel.gripLimit + .001);
  }
  assert(car.speed > 6 && Math.abs(car.yaw) > .10);
  assert(dynamics.wheels.some(wheel => Math.abs(wheel.omega) > 5));
  car.chassis.setTranslation({ x: car.x, y: 4, z: car.z }, true);
  car.step(dt, { gas: true });
  assert.equal(car.grounded, 0);
  assert(dynamics.wheels.every(wheel => wheel.load === 0 && wheel.force === 0));
});

withCar({ steering: 1.25 }, car => {
  const parkingLimit = car.steeringLimit();
  const previousLimit = () => Math.atan(CAR.wheelbase * 16 / (Math.hypot(car.speed, car.sideSpeed) ** 2 + 24)) * 1.25;
  car.setVelocity({ x: 0, y: 0, z: -25 });
  const automaticLimit = previousLimit();
  assert.equal(car.steeringLimit(), automaticLimit);

  car.setTuning({ steeringSpeedReduction: .5 });
  const widerLimit = car.steeringLimit();
  assert(widerLimit > automaticLimit && widerLimit < parkingLimit);
  car.setVelocity({ x: 0, y: 0, z: -35 });
  assert(car.steeringLimit() < widerLimit);
  car.setVelocity({ x: 0, y: 0, z: -25 });
  car.setTuning({ steeringSpeedReduction: 2 });
  assert(car.steeringLimit() < automaticLimit);
  car.setTuning({ steeringSpeedReduction: 0 });
  assert.equal(car.steeringLimit(), parkingLimit);
  car.step(dt, { turn: 1 });
  assert(car.steer > 0 && car.wheelSteering(0) > 0);

  car.setTuning({ steeringSpeedReduction: LAB_VEHICLE_DEFAULTS.steeringSpeedReduction });
  car.setVelocity({ x: 0, y: 0, z: -25 });
  assert.equal(car.steeringLimit(), previousLimit());
  car.setVelocity({ x: 0, y: 0, z: 0 });
  assert.equal(car.steeringLimit(), parkingLimit);
});

withCar({}, car => {
  function limitAt(speedKph, highSpeedSteering = 1) {
    car.setTuning({ highSpeedSteering });
    car.setVelocity({ x: 0, y: 0, z: -speedKph / 3.6 });
    return car.steeringLimit();
  }

  assert.equal(limitAt(55, 2), limitAt(55));
  const transitionRatio = limitAt(80, 2) / limitAt(80);
  assert(transitionRatio > 1.45 && transitionRatio < 1.55);
  const highwayLimit = limitAt(110);
  assert.equal(limitAt(110, 2), 2 * highwayLimit);
  assert.equal(limitAt(110, .5), .5 * highwayLimit);

  car.setTuning({ steeringSpeedReduction: 0 });
  assert.equal(limitAt(110, 2), limitAt(0));
});

function highwayTurn(highSpeedSteering) {
  return withCar({ highSpeedSteering }, (car, dynamics) => {
    const speed = 110 / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    dynamics.wheels.forEach(wheel => { wheel.omega = speed / CAR.radius; });
    for (let i = 0; i < 30; i++) car.step(dt, { turn: 1 });
    return { angle: car.wheelSteering(0), yaw: car.yaw };
  });
}

const narrowHighwayTurn = highwayTurn(.5);
const wideHighwayTurn = highwayTurn(2);
assert(wideHighwayTurn.angle > 3 * narrowHighwayTurn.angle && wideHighwayTurn.yaw > narrowHighwayTurn.yaw);

function steeringReversal(tuning) {
  return withCar(tuning, (car, dynamics) => {
    const speed = 50 / 3.6;
    car.setVelocity({ x: 0, y: 0, z: -speed });
    dynamics.wheels.forEach(wheel => { wheel.omega = speed / CAR.radius; });
    let roll = 0;
    let minimumContacts = 4;
    for (let i = 0; i < 480; i++) {
      car.step(dt, { turn: i < 85 ? 1 : i < 165 ? -1 : 0 });
      roll = Math.max(roll, Math.abs(car.roll));
      minimumContacts = Math.min(minimumContacts, car.grounded);
      assert(car.upY > 0, 'The flat-road reversal should not trigger a rollover');
    }
    return { degrees: roll * 180 / Math.PI, minimumContacts };
  });
}

const standardRoll = steeringReversal({});
const disconnectedBars = steeringReversal({ frontAntiRoll: 0, rearAntiRoll: 0 });
const highCenter = steeringReversal({ centerHeight: .80 });
assert(standardRoll.degrees > 2 && standardRoll.minimumContacts === 4);
assert(disconnectedBars.degrees > standardRoll.degrees * 1.2);
assert(highCenter.degrees > standardRoll.degrees * 2 && highCenter.minimumContacts < 4);

function sideImpact(rollAssist) {
  return withCar({ rollAssist }, (car, dynamics) => {
    car.setVelocity({ x: 40 / 3.6, y: 0, z: 0 });
    let peakRoll = 0, minimumUp = 1, peakAssist = 0;
    for (let i = 0; i < 720; i++) {
      car.step(dt);
      peakRoll = Math.max(peakRoll, Math.abs(car.roll));
      minimumUp = Math.min(minimumUp, car.upY);
      peakAssist = Math.max(peakAssist, Math.abs(dynamics.rollAssistTorque));
    }
    return { angle: peakRoll * 180 / Math.PI, minimumUp, peakAssist };
  }, { useSideCurb: true });
}

const unassistedImpact = sideImpact(0);
const assistedImpact = sideImpact(.65);
const fullAssistImpact = sideImpact(1);
assert(unassistedImpact.minimumUp < 0 && unassistedImpact.peakAssist === 0);
assert(assistedImpact.minimumUp > .5 && assistedImpact.peakAssist > 100, JSON.stringify(assistedImpact));
assert(fullAssistImpact.angle > 21.9 && fullAssistImpact.angle < 22.01 && fullAssistImpact.minimumUp > 0);

withCar({ rollAssist: 1 }, (car, dynamics) => {
  const yaw = 1;
  const sy = Math.sin(yaw / 2), cy = Math.cos(yaw / 2);
  const sr = Math.sin(-.3), cr = Math.cos(-.3);
  car.chassis.setTranslation({ x: 0, y: 7, z: 0 }, true);
  car.chassis.setRotation({ x: sy * sr, y: sy * cr, z: cy * sr, w: cy * cr }, true);
  car.chassis.setAngvel({ x: 0, y: 0, z: 0 }, true);
  car.setVelocity({ x: 1, y: 2, z: -6 });
  car.step(dt);
  assert(Math.abs(car.yaw - yaw) < 1e-5, 'The roll limit should preserve heading');
  assert(Math.abs(car.roll + FULL_ASSIST_ROLL_LIMIT) < 1e-5);

  // Hit both stops in flight while steering inputs and gravity continue.
  car.chassis.setAngvel({ x: 8 * Math.cos(yaw), y: 1, z: -8 * Math.sin(yaw) }, true);
  let peakPitch = 0;
  for (let i = 0; i < 90; i++) {
    car.step(dt, { gas: true, turn: 1 });
    peakPitch = Math.max(peakPitch, Math.abs(car.pitch));
    assert(Math.abs(car.roll) <= FULL_ASSIST_ROLL_LIMIT + 1e-5);
    assert(Math.abs(car.pitch) <= FULL_ASSIST_PITCH_LIMIT + 1e-5);
    assert(car.upY > 0 && car.grounded === 0);
    assert.equal(dynamics.rollAssistTorque, 0);
  }
  assert(peakPitch > FULL_ASSIST_PITCH_LIMIT - 1e-5);
  assert(Math.abs(car.yaw - yaw) > .2, 'The stop should allow yaw');
  assert(car.y < 6.5 && car.velocity.y < -4 && car.velocity.z < -5.9, 'The car should continue on its flight path');
  for (let i = 0; i < 480; i++) {
    car.step(dt);
    assert(Math.abs(car.roll) <= FULL_ASSIST_ROLL_LIMIT + 1e-5);
    assert(Math.abs(car.pitch) <= FULL_ASSIST_PITCH_LIMIT + 1e-5);
  }
  assert.equal(car.grounded, 4, 'The car should settle on its wheels after landing');
});

function lateralSpeedAfterStep(rollAssist) {
  return withCar({ rollAssist }, (car, dynamics) => {
    const roll = FULL_ASSIST_ROLL_LIMIT;
    car.chassis.setTranslation({ x: 0, y: car.y + .17, z: 0 }, true);
    car.chassis.setRotation({ x: 0, y: 0, z: Math.sin(roll / 2), w: Math.cos(roll / 2) }, true);
    car.chassis.setAngvel({ x: 0, y: 0, z: 0 }, true);
    car.setVelocity({ x: -8, y: 0, z: -8 });
    dynamics.wheels.forEach(wheel => { wheel.omega = 8 / CAR.radius; });
    car.step(dt);
    assert(car.grounded >= 2 && dynamics.wheels.some(wheel => wheel.load > 100));
    return Math.abs(car.velocity.x);
  });
}

const lateralSpeed95 = lateralSpeedAfterStep(.95);
const lateralSpeed100 = lateralSpeedAfterStep(1);
assert(lateralSpeed100 > lateralSpeed95 + .015, 'At the roll stop tyres should let the car slide farther sideways');

withCar({}, car => {
  const roll = .38;
  for (const yaw of [0, Math.PI / 2, Math.PI]) {
    const sy = Math.sin(yaw / 2), cy = Math.cos(yaw / 2);
    const sr = Math.sin(roll / 2), cr = Math.cos(roll / 2);
    car.chassis.setRotation({ x: sy * sr, y: sy * cr, z: cy * sr, w: cy * cr }, true);
    car.readState();
    assert(Math.abs(car.roll - roll) < 1e-5, 'Roll should be relative to the car heading');
  }
});

withCar({}, (car, dynamics) => {
  const speed = 35 / 3.6;
  car.setVelocity({ x: 0, y: 0, z: -speed });
  dynamics.wheels.forEach(wheel => { wheel.omega = speed / CAR.radius; });
  for (let i = 0; i < 1320; i++) car.step(dt);
  assert(car.upY < -.85 && car.y > .80, 'The car should come to rest on its roof shell');
  assert(Math.abs(car.speed) < .1 && car.grounded === 0);
  assert(dynamics.wheels.every(wheel => wheel.load === 0 && wheel.force === 0));
  car.setTuning({ rollAssist: .95 });
  car.step(dt);
  assert.equal(dynamics.rollAssistTorque, 0);
  assert(car.upY < -.85);
}, { useBank: true });

console.log('Lab physics passed', {
  mercedesPoweredLockDeg: [poweredLeft, poweredRight].map(angle => angle.toFixed(2)),
  mercedesReverseRiseCm: (reverseRise * 100).toFixed(2),
  mercedesBrakeToReverseRiseCm: (brakeToReverseRise * 100).toFixed(2),
  mercedesLeftRightLeanDeg: [leftLean, rightLean].map(angle => angle.toFixed(2)),
  frontSag950kg: Math.round(lightSag * 1000) + ' mm',
  frontSag1650kg: Math.round(heavySag * 1000) + ' mm',
  bumpRebound: [bump.firstRebound, bump.secondRebound].map(height => (height * 1000).toFixed(1) + ' mm'),
  bumpPitch: [bump.firstPitch, bump.secondPitch].map(angle => angle.toFixed(2) + '°'),
  frequencyDamping: [slowStrokeDamping, fastStrokeDamping].map(Math.round),
  postBumpMotionMM: [bump.lateMotion, adaptiveBump.lateMotion].map(value => (value * 1000).toFixed(1)),
  dryStop: dryStop.toFixed(1) + ' m',
  braking80to5Meters: Object.fromEntries(Object.entries(roadBraking).map(([key, m]) => [key, +m.toFixed(1)])),
  lowGripStop: lowGripStop.toFixed(1) + ' m',
  speedAfterOneSecondAt50: [stockEngine.speed, largerEngine.speed, maxEngine.speed]
    .map(speed => speed.toFixed(1) + ' km/h'),
  launchAt3L: Object.fromEntries(Object.entries(launch).map(([mode, speed]) => [mode, speed.toFixed(1) + ' km/h'])),
  afterOneSecond70And140Nm: [lowTorque.speed, highTorque.speed].map(speed => +speed.toFixed(1)),
  afterOneSecond90And180Ps: [lowPower.speed, highPower.speed].map(speed => +speed.toFixed(1)),
  highwayWheelAngle50And200Percent: [narrowHighwayTurn, wideHighwayTurn]
    .map(turn => (turn.angle * 180 / Math.PI).toFixed(1) + '°'),
  standardRoll: standardRoll.degrees.toFixed(1) + '°',
  highCenterRoll: highCenter.degrees.toFixed(1) + '°',
  sideImpactRoll0_65_100Percent: [unassistedImpact.angle, assistedImpact.angle, fullAssistImpact.angle]
    .map(angle => angle.toFixed(1) + '°'),
  fullAssistAirborneLimits: true,
  lateralSpeed95And100Percent: [lateralSpeed95, lateralSpeed100].map(speed => speed.toFixed(3) + ' m/s'),
  roofRestAfterBank: true,
});
