import assert from 'node:assert/strict';
import { CAR, LabVehicleDynamics, PhysicsVehicle, RAPIER, createSimulationWorld, createWorld, initPhysics } from '../index.mjs';
import { CabinMotion } from '../src/shared/cabin-motion.mjs';

await initPhysics();
const ground = () => RAPIER.ColliderDesc.cuboid(600, .2, 600).setTranslation(0, -.2, 0);
const makeWorld = (...extra) => createSimulationWorld({ terrain: [{ collider: ground() }, ...extra] });

// Count native World.step calls separately for terrain setup and simulation.
{
  const nativeStep = RAPIER.World.prototype.step;
  let calls = 0;
  RAPIER.World.prototype.step = function (...args) {
    calls++;
    return nativeStep.apply(this, args);
  };
  let world;
  try {
    world = await makeWorld();
    assert.equal(calls, 1, 'Fixed terrain is published once, before actor creation.');
    const a = world.spawnVehicle('a', { spawn: { x: -8, y: 30 } });
    const b = world.spawnVehicle('b', { spawn: { x: 8, y: 30 } });
    assert.equal(calls, 1, 'Spawning must never integrate the world.');
    assert.equal(a.tick, 0);
    assert.equal(a.velocity.y, 0);
    assert.equal(world.getVehicleSnapshot('b'), b);
    assert.throws(() => world.spawnVehicle('b'), /already exists/);
    assert.throws(() => world.step({ missing: { gas: true } }), /Unknown vehicle/);
    assert.equal(calls, 1);
    for (let i = 0; i < 120; i++) world.step();
    assert.equal(calls - 1, 120);
    assert.equal(world.tick, 120);
    assert.equal(world.time, 1);
    const before = world.getVehicleSnapshot('b');
    assert(Math.abs(before.velocity.y + 9.81) < .002, before.velocity.y);
    assert.equal(world.getVehicleSnapshot('a').velocity.y, before.velocity.y);
    const reset = world.resetVehicle('a', { x: -8, y: 26 });
    assert.equal(reset.tick, 120);
    assert.equal(reset.velocity.y, 0);
    assert.equal(reset.distance, 0);
    assert(reset.wheelState.every(wheel => !wheel.contact && wheel.load === 0 && wheel.omega === 0));
    world.removeVehicle('a');
    assert.throws(() => world.getVehicleSnapshot('a'), /Unknown vehicle/);
    world.spawnVehicle('c', { spawn: { x: 24, y: 28 } });
    assert.equal(world.getVehicleSnapshot('b'), before);
    assert.equal(world.tick, 120);
    assert.equal(calls, 121);
    const retained = structuredClone(before);
    assert.throws(() => { before.velocity.y = 0; }, TypeError);
    assert.throws(() => { before.wheelState[0].length = 1; }, TypeError);
    world.step();
    assert.deepEqual(before, retained);
    const after = world.getVehicleSnapshot('b');
    assert.notEqual(after, before);
    assert.equal(after.x, before.x);
    assert.equal(after.z, before.z);
    assert(Math.abs(after.velocity.y - before.velocity.y + 9.81 / 120) < .0001);
    assert(Math.abs(after.y - before.y - before.velocity.y / 120) < .001);
  } finally {
    world?.dispose();
    RAPIER.World.prototype.step = nativeStep;
  }
}

// Regression for Rapier 0.21: transform propagation alone leaves the ray
// query broad phase stale, and the managed API has fresh support on tick 1.
{
  const raw = createWorld();
  const cast = x => raw.castRay(new RAPIER.Ray({ x, y: 2, z: 0 }, { x: 0, y: -1, z: 0 }), 10, true);
  try {
    const tile = raw.createCollider(RAPIER.ColliderDesc.cuboid(2, .2, 2));
    assert.equal(cast(0), null);
    raw.step();
    assert(cast(0));
    tile.setTranslation({ x: 50, y: 0, z: 0 });
    raw.propagateModifiedBodyPositionsToColliders();
    assert.equal(cast(50), null);
    raw.step();
    assert(cast(50));
  } finally {
    raw.free();
  }

  const world = await createSimulationWorld({ terrain: [
    { collider: RAPIER.ColliderDesc.cuboid(5, .2, 5).setTranslation(0, -.2, 0) },
    { collider: RAPIER.ColliderDesc.cuboid(5, .2, 5).setTranslation(50, .8, 0) },
  ] });
  try {
    assert.equal(world.spawnVehicle('car').grounded, 0);
    const first = world.step().vehicles[0];
    assert.equal(first.grounded, 4);
    assert(first.wheelState.every(wheel => wheel.load > 0));
    world.resetVehicle('car', { x: 50, y: 1 });
    assert.equal(world.tick, 1);
    const afterTeleport = world.step().vehicles[0];
    assert.equal(afterTeleport.grounded, 4);
    assert(afterTeleport.wheelState.every(wheel => wheel.load > 0));
    world.resetVehicle('car', { x: 25 });
    assert.equal(world.step().vehicles[0].grounded, 0, 'Reset must drop the old surface contact.');
  } finally {
    world.dispose();
  }
}

// Independent inputs, tick order, deterministic replay and actor-owned events.
async function twoVehicles() {
  const world = await makeWorld();
  try {
    world.spawnVehicle('driver', { spawn: { x: -15 } });
    world.spawnVehicle('idle', { spawn: { x: 15 } });
    const trace = [];
    for (let i = 0; i < 240; i++) {
      trace.push(world.step({ idle: { turn: -.3 }, driver: { gas: true, turn: .25 } }));
    }
    const [driver, idle] = trace.at(-1).vehicles;
    assert.equal(driver.id, 'driver');
    assert.equal(idle.id, 'idle');
    assert(driver.speed > 3 && Math.abs(idle.speed) < .1);
    assert(driver.steer > 0 && idle.steer < 0);
    return trace;
  } finally {
    world.dispose();
  }
}
assert.deepEqual(await twoVehicles(), await twoVehicles(), 'Identical inputs reproduce every tick in this runtime.');

{
  const wall = { collider: RAPIER.ColliderDesc.cuboid(3, 2, .2).setTranslation(25, 1, -8) };
  const world = await makeWorld(wall);
  try {
    world.spawnVehicle('a', { spawn: { z: 7 } });
    world.spawnVehicle('b', { spawn: { z: -7, yaw: Math.PI } });
    world.spawnVehicle('observer', { spawn: { x: -20 } });
    let pair;
    for (let i = 0; i < 360 && !pair; i++) {
      const step = world.step({ a: { gas: true }, b: { gas: true } });
      if (step.collisions.some(({ a, b, forceN }) => [a, b].includes('a') && [a, b].includes('b') && forceN > 0)) pair = step;
    }
    assert(pair, 'Two driven chassis must report their contact.');
    assert(pair.vehicles[0].event.collision > 0 && pair.vehicles[1].event.collision > 0);
    assert.equal(pair.vehicles[2].event.collision, 0);
    world.removeVehicle('b');
    world.resetVehicle('a', { x: 25 });
    let staticHit;
    for (let i = 0; i < 360 && !staticHit; i++) {
      const step = world.step({ a: { gas: true } });
      if (step.collisions.some(({ a, b }) => [a, b].includes('a') && [a, b].includes(null)) &&
          step.vehicles[0].event.collision > 0) staticHit = step;
    }
    assert(staticHit, 'A contact with fixed terrain has one vehicle owner.');
    assert(staticHit.collisions.every(({ a, b }) => a !== 'b' && b !== 'b'));
    assert.equal(staticHit.vehicles[1].event.collision, 0);
  } finally {
    world.dispose();
  }
}

// Match the legacy settling duration explicitly before comparing the same
// inputs across the two APIs. Managed elapsed time includes the warm-up.
for (const automaticShift of [false, true]) {
  const legacyWorld = createWorld();
  const pavement = legacyWorld.createCollider(ground());
  pavement.userData = { surface: 'paved' };
  legacyWorld.step();
  const tuning = { drivetrain: 'rwd', engineMode: 'rated' };
  const legacy = new PhysicsVehicle(legacyWorld, { x: 0, y: 0, z: 0 }, { dynamics: new LabVehicleDynamics(CAR), tuning });
  const cabin = automaticShift ? new CabinMotion() : null;
  cabin?.reset(legacy);
  const world = await makeWorld();
  try {
    world.spawnVehicle('car', { tuning, automaticShift });
    for (let i = 0; i < 100; i++) world.step();
    let maxDistanceDelta = 0;
    const startDistance = world.getVehicleSnapshot('car').distance;
    for (let i = 0; i < 960; i++) {
      const input = i < 500 ? { gas: true, turn: i < 250 ? 0 : .4 } : { brake: true };
      const legacyInput = cabin ? { ...input, gear: cabin.shift.gear, driveScale: cabin.shift.driveScale } : input;
      const event = legacy.step(world.tickSeconds, legacyInput);
      cabin?.step(world.tickSeconds, legacy, legacyInput, event);
      const managed = world.step({ car: input }).vehicles[0];
      if (cabin) {
        assert.equal(managed.gear, cabin.shift.gear, `Gear at tick ${i + 1}`);
        assert.equal(managed.driveScale, cabin.shift.driveScale, `Drive scale at tick ${i + 1}`);
      }
      assert.deepEqual(managed.velocity, legacy.velocity, `Velocity at tick ${i + 1}`);
      assert.deepEqual(managed.rotation, legacy.rotation, `Rotation at tick ${i + 1}`);
      assert.deepEqual([managed.x, managed.y, managed.z], [legacy.x, legacy.y, legacy.z], `Pose at tick ${i + 1}`);
      assert.equal(managed.event.acceleration, event.acceleration, `Acceleration at tick ${i + 1}`);
      managed.wheelState.forEach((wheel, corner) => {
        const state = legacy.dynamics.wheels[corner];
        for (const key of ['omega', 'load', 'slipRatio', 'slipAngle', 'longitudinalForce', 'lateralForce']) {
          assert.equal(wheel[key], state[key], `Wheel ${corner} ${key} at tick ${i + 1}`);
        }
      });
      maxDistanceDelta = Math.max(maxDistanceDelta, Math.abs(managed.distance - startDistance - legacy.distance));
    }
    assert(maxDistanceDelta < 1e-10, maxDistanceDelta);
    console.log(`Managed vs legacy (${automaticShift ? 'automatic shift' : 'direct input'}): 960 exact pose, velocity, and tire ticks, distance delta ${maxDistanceDelta} m.`);
  } finally {
    legacy.dispose();
    legacyWorld.free();
    world.dispose();
  }
}

console.log('SimulationWorld passed: fixed ticks, actor lifecycle, terrain queries, ownership, snapshots, and replay.');
