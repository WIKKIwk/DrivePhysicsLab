import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { performance } from 'node:perf_hooks';
import { CAR, LabVehicleDynamics, PhysicsVehicle, RAPIER, createWorld, initPhysics } from '../index.mjs';
import { CabinMotion } from '../src/shared/cabin-motion.mjs';

const dt = 1 / 120;
const spawn = { x: 0, y: 0, z: 0 };
const fixture = new URL('./fixtures/single-vehicle-baseline.json', import.meta.url);
const cases = [
  { name: 'acceleration-and-shifts', tuning: { engineMode: 'rated', drivetrain: 'rwd' },
    ticks: 960, checkpoints: [0, 120, 240, 480, 720, 960], input: () => ({ gas: true }) },
  { name: 'steering-and-combined-slip', speed: 14,
    ticks: 360, checkpoints: [0, 60, 120, 180, 240, 360],
    input: tick => ({ gas: true, turn: tick < 120 ? .45 : tick < 240 ? -.45 : 0 }) },
  { name: 'dry-braking', speed: 80 / 3.6, tuning: { roadCondition: 'dry' },
    ticks: 240, checkpoints: [0, 30, 60, 120, 180, 240], input: () => ({ brake: true }) },
  { name: 'ice-braking-and-locked-slip', speed: 80 / 3.6, tuning: { roadCondition: 'ice' },
    ticks: 360, checkpoints: [0, 30, 60, 120, 240, 360], input: () => ({ brake: true }) },
  { name: 'suspension-drop', drop: .13,
    ticks: 180, checkpoints: [0, 15, 30, 45, 90, 180], input: () => ({}) },
];

// Absolute tolerances carry the units of their columns. The captured runtime
// also checks the exact per-tick trace, including ticks between checkpoints.
const columns = {
  xM: .002, yM: .001, zM: .002, speedMps: .002, distanceM: .002, yawRad: .0002,
  steerRad: .0001, accelerationMps2: .03, gear: 0, driveScale: .00001, contacts: 0,
  frontLeftLengthM: .0005, rearLeftLengthM: .0005, frontLeftLoadN: 3, rearLeftLoadN: 3,
  frontLeftDamperN: 3, frontLeftRpm: .3, rearLeftRpm: .3, frontLeftSlip: .003, rearLeftSlip: .003,
  frontLeftSlipAngleRad: .002, frontLeftLongitudinalN: 5, frontLeftLateralN: 5,
};

function createLegacy(tuning) {
  const world = createWorld();
  const ground = world.createCollider(RAPIER.ColliderDesc.cuboid(600, .2, 600).setTranslation(0, -.2, 0));
  ground.userData = { surface: 'paved' };
  world.step();
  const dynamics = new LabVehicleDynamics(CAR);
  const car = new PhysicsVehicle(world, spawn, { dynamics, tuning });
  return { car, tick: input => car.step(dt, input), close() { car.dispose(); world.free(); } };
}

function trace(spec, createVehicle) {
  const { car, tick, close } = createVehicle(spec.tuning);
  try {
    for (let i = 0; i < 180; i++) tick({});
    if (spec.speed) {
      car.setVelocity({ x: 0, y: 0, z: -spec.speed });
      car.dynamics.wheels.forEach(wheel => { wheel.omega = spec.speed / CAR.radius; });
    }
    if (spec.drop) {
      const pose = car.chassis.translation();
      car.chassis.setTranslation({ ...pose, y: pose.y + spec.drop }, true);
      car.readState();
    }
    const cabin = new CabinMotion();
    cabin.reset(car);
    const startDistance = car.distance;
    const rows = [], shifts = [];
    function sample(acceleration) {
      const [front, , rear] = car.dynamics.wheels;
      rows.push([car.x, car.y, car.z, car.speed, car.distance - startDistance, car.yaw,
        car.steer, acceleration, cabin.shift.gear, cabin.shift.driveScale, car.grounded,
        front.length, rear.length, front.load, rear.load, front.damperForce,
        front.omega * 30 / Math.PI, rear.omega * 30 / Math.PI, front.slipRatio, rear.slipRatio,
        front.slipAngle, front.longitudinalForce, front.lateralForce]);
    }
    sample(0);
    for (let i = 0; i < spec.ticks; i++) {
      const gear = cabin.shift.gear;
      const input = { ...spec.input(i), driveScale: cabin.shift.driveScale, gear };
      const event = tick(input);
      cabin.step(dt, car, input, event);
      if (cabin.shift.gear !== gear) shifts.push([i + 1, cabin.shift.gear]);
      sample(event.acceleration);
    }
    return { rows, shifts };
  } finally {
    close();
  }
}

function capture(createVehicle) {
  return Object.fromEntries(cases.map(spec => {
    const { rows, shifts } = trace(spec, createVehicle);
    assert(rows.every(row => row.every(value => value === null || Number.isFinite(value))), spec.name);
    return [spec.name, {
      traceSha256: createHash('sha256').update(JSON.stringify(rows)).digest('hex'),
      shifts,
      checkpoints: Object.fromEntries(spec.checkpoints.map(tick => [tick, rows[tick]])),
    }];
  }));
}

await initPhysics();
const runtime = { node: process.version, v8: process.versions.v8, platform: process.platform,
  arch: process.arch, rapier: RAPIER.version() };

if (process.argv.includes('--capture')) {
  const source = execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  const baseline = { source, runtime, tickHz: 120, columns: Object.keys(columns), cases: capture(createLegacy) };
  const json = JSON.stringify(baseline, null, 2).replace(/\[\n\s+(-?\d[\s\S]*?)\n\s+\]/g,
    (match, values) => values.includes('[') ? match : '[' + values.replace(/\s+/g, ' ').trim() + ']');
  console.log(json);
} else if (process.argv.includes('--benchmark')) {
  capture(createLegacy);
  capture(createLegacy);
  const runsMs = Array.from({ length: 7 }, () => {
    const start = performance.now();
    capture(createLegacy);
    return +(performance.now() - start).toFixed(2);
  });
  console.log(JSON.stringify({ runtime, runsMs, medianMs: [...runsMs].sort((a, b) => a - b)[3] }));
} else {
  const expected = JSON.parse(await readFile(fixture, 'utf8'));
  const pinned = Object.entries(runtime).every(([key, value]) => expected.runtime[key] === value);
  const actual = capture(createLegacy);
  assert.deepEqual(Object.keys(actual), Object.keys(expected.cases));
  assert.deepEqual(Object.keys(columns), expected.columns);
  for (const [name, found] of Object.entries(actual)) {
    const reference = expected.cases[name];
    assert.deepEqual(found.shifts, reference.shifts, `${name}: gear transitions`);
    assert.deepEqual(Object.keys(found.checkpoints), Object.keys(reference.checkpoints));
    for (const [tick, row] of Object.entries(found.checkpoints)) {
      Object.entries(columns).forEach(([column, tolerance], i) => {
        const target = reference.checkpoints[tick][i];
        const label = `${name} tick ${tick} ${column}: ${row[i]} vs ${target}`;
        if (target === null || row[i] === null) assert.equal(row[i], target, label);
        else assert(Math.abs(row[i] - target) <= tolerance, label);
      });
    }
    if (pinned) assert.equal(found.traceSha256, reference.traceSha256, `${name}: exact tick trace`);
  }
  console.log(`Single-vehicle baseline passed (${Object.keys(actual).length} scenarios${pinned ? ', exact tick traces' : ''}).`);
}
