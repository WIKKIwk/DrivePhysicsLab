import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { CAR, RAPIER, LabVehicleDynamics, PhysicsVehicle, createWorld, initPhysics } from '../core.mjs';
import { LabAerodynamics } from '../src/lab/lab-aerodynamics.mjs';
import { LabDamper } from '../src/lab/lab-dampers.mjs';
import { LAB_ROADS, pavedTireImpulse } from '../src/lab/lab-tires.mjs';
import { runScenario } from '../experiments.mjs';

await initPhysics();
const g = 9.81;
const rows = [];
const observations = [];
const mean = values => values.reduce((sum, value) => sum + value, 0) / values.length;
function check(name, expected, measured, tolerance, unit, rule = 'absolute') {
  const error = rule === 'upper limit' ? Math.max(0, measured - expected) : Math.abs(measured - expected);
  rows.push({ name, expected, measured, error, tolerance, unit, rule,
    pass: Number.isFinite(error) && error <= tolerance });
}

function withCar(tuning, callback, { geometry = CAR, hz = 120 } = {}) {
  const world = createWorld();
  const dt = 1 / hz;
  world.timestep = dt;
  world.createCollider(RAPIER.ColliderDesc.cuboid(600, .2, 600).setTranslation(0, -.2, 0)).userData = { surface: 'paved' };
  world.step();
  const dynamics = new LabVehicleDynamics(geometry);
  const car = new PhysicsVehicle(world, { x: 0, y: 0, z: 0 }, { dynamics, tuning });
  try {
    for (let i = 0; i < 6 * hz; i++) car.step(dt);
    return callback(car, dynamics, dt);
  } finally {
    car.dispose();
    world.free();
  }
}

// Equilibrium force and moment balance. The means remove the small residual
// settling oscillation before comparing to the linear wheel-rate formula.
{
  const mass = 1250, frontWeight = .60, wheelRates = [32000, 28000];
  withCar({ mass, frontWeight, dragCoefficient: 0 }, (car, dynamics, dt) => {
    const stats = [[], []];
    for (let i = 0; i < 120; i++) {
      car.step(dt);
      for (let axle = 0; axle < 2; axle++) {
        const [left, right] = dynamics.wheels.slice(axle * 2, axle * 2 + 2);
        stats[axle].push({ load: left.load + right.load, sag: CAR.restLength - (left.length + right.length) / 2 });
      }
    }
    for (const [axle, samples] of stats.entries()) {
      const fraction = axle === 0 ? frontWeight : 1 - frontWeight;
      const load = mass * g * fraction;
      check(`Static axle ${axle} load`, load, mean(samples.map(x => x.load)), .02 * load, 'N');
      check(`Static axle ${axle} mean sag`, load / (2 * wheelRates[axle]), mean(samples.map(x => x.sag)), .004, 'm');
    }
  });
}

// Slow acceleration and braking windows stay away from the initial pitch
// transient. Loads and acceleration are compared over the same intervals.
{
  const mass = 1250, frontWeight = .60, height = .59;
  const frontZ = (CAR.wheels[0].z + CAR.wheels[1].z) / 2;
  const rearZ = (CAR.wheels[2].z + CAR.wheels[3].z) / 2;
  withCar({ mass, frontWeight, centerHeight: height, dragCoefficient: 0, drivetrain: 'rwd' }, (car, dynamics, dt) => {
    const all = [];
    for (let i = 0; i < 780; i++) {
      const step = car.step(dt, i < 600 ? { gas: true } : { brake: true });
      all.push({ speed: car.speed, acc: step.acceleration, front: dynamics.wheels[0].load + dynamics.wheels[1].load });
    }
    for (const [label, samples] of [['Acceleration', all.slice(420, 540)], ['Braking', all.slice(650, 710)]]) {
      const acceleration = mean(samples.map(sample => sample.acc));
      const expected = -mass * acceleration * height / (rearZ - frontZ);
      const measured = mean(samples.map(sample => sample.front)) - mass * g * frontWeight;
      assert(samples.every(sample => sample.speed > 2));
      check(`${label} longitudinal weight transfer`, expected, measured, .12 * Math.abs(expected), 'N');
    }
  });
}

// Rapier force/integration verification with known external deceleration.
// Exclude tires and drag so there is an independent closed-form reference.
{
  const world = createWorld();
  const dt = 1 / 120, mass = 1000, initialSpeed = 20, deceleration = 5, n = 360;
  try {
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setGravityScale(0).setCanSleep(false)
      .setAdditionalMass(mass).setLinvel(initialSpeed, 0, 0));
    body.recomputeMassPropertiesFromColliders();
    body.addForce({ x: -mass * deceleration, y: 0, z: 0 }, true);
    for (let i = 0; i < n; i++) world.step();
    const time = n * dt;
    const semiImplicit = initialSpeed * time - deceleration * dt * dt * n * (n + 1) / 2;
    check('Constant-deceleration final speed', initialSpeed - deceleration * time, body.linvel().x, .002, 'm/s');
    check('Constant-deceleration continuous distance', initialSpeed * time - .5 * deceleration * time * time,
      body.translation().x, .066, 'm');
    check('Constant-deceleration distance below the semi-implicit lower bound', 0,
      Math.max(0, semiImplicit - body.translation().x), .002, 'm', 'upper limit');
    check('Constant-deceleration distance above the continuous upper bound', 0,
      Math.max(0, body.translation().x - (initialSpeed * time - .5 * deceleration * time * time)), .002, 'm', 'upper limit');
  } finally {
    world.free();
  }
}

{
  const scenario = JSON.parse(await readFile(new URL('../scenarios/constant-radius-cornering.json', import.meta.url), 'utf8'));
  const { trace } = await runScenario(scenario);
  const [a, b, c] = [900, 1110, 1320].map(tick => trace[tick - 1].vehicles[0]);
  const d = (one, other) => Math.hypot(one.x - other.x, one.z - other.z);
  const twiceArea = Math.abs((b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x));
  const radius = d(a, b) * d(b, c) * d(c, a) / (2 * twiceArea);
  const v = Math.hypot(b.velocity.x, b.velocity.z);
  const before = trace[1103].vehicles[0], after = trace[1115].vehicles[0];
  const lateralAcceleration = Math.hypot(after.velocity.x - before.velocity.x, after.velocity.z - before.velocity.z) / .1;
  check('Steady turn centripetal acceleration', v * v / radius, lateralAcceleration, .05, 'm/s²');
  check('Steady turn low-slip bicycle radius', CAR.wheelbase / Math.tan(Math.abs(b.steer)), radius, 3, 'm');
}

// A base drop expressed as an upward relative displacement from equilibrium.
// Symmetric equal-rate corners isolate heave, with no pitch or tire slip excitation.
for (const hz of [120, 240, 480]) {
  const mass = 1250, k = 4 * 32000, c = 4 * 1200, amplitude = .04;
  const natural = Math.sqrt(k / mass), zeta = c / (2 * Math.sqrt(k * mass));
  const decay = zeta * natural, damped = natural * Math.sqrt(1 - zeta * zeta);
  const geometry = { ...CAR, wheels: CAR.wheels.map((_, i) => ({
    x: i % 2 === 0 ? -.76 : .76, z: i < 2 ? -CAR.wheelbase / 2 : CAR.wheelbase / 2, front: i < 2,
  })) };
  const energy = ({ y, v }) => .5 * k * y * y + .5 * mass * v * v;
  withCar({ mass, frontWeight: .5, frontSpring: 32, rearSpring: 32, compression: 1200, rebound: 1200,
    frontAntiRoll: 0, rearAntiRoll: 0, dragCoefficient: 0 }, (car, dynamics, dt) => {
    const origin = car.chassis.translation();
    car.chassis.setTranslation({ ...origin, y: origin.y + amplitude }, true);
    car.setVelocity({ x: 0, y: 0, z: 0 });
    const trace = [{ y: car.y - origin.y, v: 0 }];
    let maxResponseError = 0, dissipation = 0, maxEnergyIncrease = 0, maxDamperPower = 0;
    for (let i = 1; i <= hz * 2.5; i++) {
      car.step(dt);
      assert.equal(car.grounded, 4, 'Linear heave fixture must stay in contact.');
      assert(dynamics.wheels.every(wheel => wheel.length > geometry.restLength - .18));
      const sample = { y: car.y - origin.y, v: car.velocity.y };
      const previous = trace.at(-1);
      maxDamperPower = Math.max(maxDamperPower, previous.v * dynamics.wheels.reduce((sum, wheel) => sum + wheel.damperForce, 0));
      const t = i * dt;
      const expected = amplitude * Math.exp(-decay * t) * (Math.cos(damped * t) + decay / damped * Math.sin(damped * t));
      maxResponseError = Math.max(maxResponseError, Math.abs(sample.y - expected));
      dissipation += c * .5 * (sample.v ** 2 + previous.v ** 2) * dt;
      maxEnergyIncrease = Math.max(maxEnergyIncrease, energy(sample) - energy(previous));
      trace.push(sample);
    }
    const minima = trace.map((sample, i) => ({ ...sample, i })).filter(({ y, i }) =>
      i > 0 && i < trace.length - 1 && y < -.001 && y < trace[i - 1].y && y <= trace[i + 1].y);
    assert(minima.length >= 2, 'Two damped troughs are required.');
    const [first, second] = minima;
    const decrement = Math.log(first.y / second.y);
    const measuredZeta = decrement / Math.hypot(2 * Math.PI, decrement);
    const measuredNatural = 2 * Math.PI / ((second.i - first.i) * dt * Math.sqrt(1 - measuredZeta ** 2));
    if (hz === 240) {
      check('Suspension step response maximum residual', 0, maxResponseError, .002, 'm', 'upper limit');
      check('Heave natural frequency', natural / (2 * Math.PI), measuredNatural / (2 * Math.PI), .05, 'Hz');
      check('Heave damping ratio from logarithmic decrement', zeta, measuredZeta, .015, '1');
      check('Passive heave damper power', 0, maxDamperPower, 1e-9, 'W', 'upper limit');
    }
    observations.push({ name: 'Full heave continuous energy balance', hz, initialJ: energy(trace[0]),
      finalJ: energy(trace.at(-1)), dissipatedJ: dissipation, maxStepIncreaseJ: maxEnergyIncrease,
      residualJ: energy(trace.at(-1)) + dissipation - energy(trace[0]) });
  }, { geometry, hz });
}

// Isolate the production linear damper from gravity and the split normal
// impulses in the full vehicle. Force is held for each integration interval.
{
  const world = createWorld();
  const dt = 1 / 240, mass = 1250, initial = 2, damping = 4800, steps = 120;
  const initialEnergy = .5 * mass * initial ** 2;
  world.timestep = dt;
  try {
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setGravityScale(0).setCanSleep(false)
      .setAdditionalMass(mass).setLinvel(initial, 0, 0));
    body.recomputeMassPropertiesFromColliders();
    const damper = new LabDamper();
    let work = 0, maximumIncrease = 0;
    for (let i = 0; i < steps; i++) {
      const oldX = body.translation().x, oldV = body.linvel().x;
      const force = damper.force(-oldV, 0, { compression: damping, rebound: damping }, dt);
      body.resetForces(true);
      body.addForce({ x: force, y: 0, z: 0 }, true);
      world.step();
      work += force * (body.translation().x - oldX);
      maximumIncrease = Math.max(maximumIncrease, .5 * mass * (body.linvel().x ** 2 - oldV ** 2));
    }
    const energy = .5 * mass * body.linvel().x ** 2;
    const discreteEnergy = initialEnergy * (1 - damping * dt / mass) ** (2 * steps);
    check('Isolated damper discrete final energy', discreteEnergy, energy, .02, 'J');
    check('Isolated damper positive energy increment', 0, maximumIncrease, 1e-9, 'J', 'upper limit');
    check('Isolated damper kinetic energy and applied work', initialEnergy, energy - work, 20, 'J');
  } finally {
    world.free();
  }
}

{
  const rho = 1.225, area = 2, speed = 30, drag = .31, front = -.1, rear = .05;
  const aero = new LabAerodynamics({ ...CAR, frontArea: area });
  const tuning = { windSpeed: 0, windBearing: 0, dragCoefficient: drag, frontLiftCoefficient: front, rearLiftCoefficient: rear };
  const qA = .5 * rho * area * speed * speed;
  const measured = [];
  const chassis = { translation: () => ({ x: 0, y: 0, z: 0 }), addForce: force => measured.push({ force }),
    addForceAtPoint: (force, point) => measured.push({ force, point }) };
  aero.configure(tuning);
  aero.apply({ chassis, velocity: { x: 0, y: 0, z: -speed }, rotation: { x: 0, y: 0, z: 0, w: 1 }, tuning });
  check('Aerodynamic drag', qA * drag, measured[0].force.z, 1e-9, 'N');
  check('Aerodynamic front lift', qA * front, measured[1].force.y, 1e-9, 'N');
  check('Aerodynamic rear lift', qA * rear, measured[2].force.y, 1e-9, 'N');
  const expectedMoment = -qA * (front * (CAR.wheels[0].z + CAR.wheels[1].z) / 2 + rear * (CAR.wheels[2].z + CAR.wheels[3].z) / 2);
  check('Aerodynamic pitch moment', expectedMoment, -measured[1].point.z * measured[1].force.y - measured[2].point.z * measured[2].force.y, 1e-9, 'N·m');
}

{
  const magic = k => Math.sin(1.9 * Math.atan(.03 * (10 * k) + .97 * Math.atan(10 * k)));
  const limit = 35, speed = 20, angle = Math.tan(6 * Math.PI / 180), slide = .85, grip = .8;
  const model = (x, y, locked = false, curve = LAB_ROADS.dry.curve) =>
    pavedTireImpulse(x * speed, y * speed, speed, 0, 0, limit, grip, angle, slide, curve, locked);
  const k = 16 / 256;
  check('Pure longitudinal slip impulse', limit * magic(k), model(k, 0).longitudinal, 1e-10, 'N·s');
  check('Pure lateral slip impulse', -.75 * grip * limit, model(0, angle / 2).lateral, 1e-10, 'N·s');
  // No adhering tread in the locked branch. The slipping impulse is along
  // the slip ray and at the intersection with the residual friction ellipse.
  const x = 2, y = .8;
  const demand = Math.hypot(x * 256 * magic(1 / 256), y * 2 / angle);
  const axisX = magic(1), axisY = grip * (slide + (1 - slide) / (1 + (demand / 2 - 1) ** 2));
  const scale = limit / Math.sqrt((x / axisX) ** 2 + (y / axisY) ** 2);
  const locked = model(x, y, true);
  check('Combined locked slip longitudinal impulse', scale * x, locked.longitudinal, 1e-10, 'N·s');
  check('Combined locked slip lateral impulse', -scale * y, locked.lateral, 1e-10, 'N·s');
  let maximumUtilization = 0, maximumPassivityViolation = 0;
  for (const road of Object.values(LAB_ROADS)) {
    for (const s of [-1, -.2, -.02, 0, .02, .2, 1]) for (const t of [-1, -.15, -.03, 0, .03, .15, 1]) {
      const { longitudinal, lateral } = model(s, t, false, road.curve);
      maximumUtilization = Math.max(maximumUtilization, Math.hypot(longitudinal / limit, lateral / (limit * grip)));
      maximumPassivityViolation = Math.max(maximumPassivityViolation, speed * (-s * longitudinal + t * lateral));
    }
  }
  check('Combined slip friction ellipse utilization', 1, maximumUtilization, 1e-10, '1', 'upper limit');
  check('Combined slip positive contact work', 0, maximumPassivityViolation, 1e-10, 'J', 'upper limit');
}

if (process.argv.includes('--json')) console.log(JSON.stringify({ runtime: process.version, rapier: RAPIER.version(), rows, observations }, null, 2));
else for (const row of rows) console.log(`${row.pass ? 'PASS' : 'FAIL'} ${row.name}: ${row.measured.toPrecision(8)} ${row.unit} (reference ${row.expected.toPrecision(8)})`);
assert.deepEqual(rows.filter(row => !row.pass).map(row => row.name), [], 'Analytical checks outside their documented tolerances');
