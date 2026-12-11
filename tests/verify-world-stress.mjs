import assert from 'node:assert/strict';
import { test } from 'node:test';
import { RAPIER, createSimulationWorld, initPhysics } from '../core.mjs';

const iterations = 12000;
const cycles = 2000;
const terrain = () => [{ collider: RAPIER.ColliderDesc.cuboid(200, .2, 2200).setTranslation(0, -.2, 0) }];

test('long-run actor churn balances native resources and leaves other actors isolated', async t => {
  assert.equal(typeof globalThis.gc, 'function', 'Run with npm run test:stress.');
  // Inspect the actual linear memory instead of treating process RSS as WASM usage.
  const instantiate = WebAssembly.instantiate;
  let memory;
  WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = Object.values((result.instance ?? result).exports).find(value => value instanceof WebAssembly.Memory);
    return result;
  };
  try {
    await initPhysics();
  } finally {
    WebAssembly.instantiate = instantiate;
  }
  assert(memory instanceof WebAssembly.Memory);
  const counts = {};
  for (const [prototype, method] of [
    ...['createRigidBody', 'removeRigidBody', 'createVehicleController', 'removeVehicleController', 'step', 'free']
      .map(method => [RAPIER.World.prototype, method]),
    [RAPIER.EventQueue.prototype, 'free'],
  ]) {
    const key = prototype === RAPIER.EventQueue.prototype ? 'freeQueue' : method;
    const original = prototype[method];
    counts[key] = 0;
    // Count calls without retaining the per-tick WASM arguments or result objects.
    prototype[method] = function (...args) {
      counts[key]++;
      return original.apply(this, args);
    };
    t.after(() => { prototype[method] = original; });
  }

  const world = await createSimulationWorld({ terrain: terrain() });
  try {
    world.spawnVehicle('parked', { spawn: { x: 8 } });
    world.spawnVehicle('driver', { spawn: { x: -8 }, automaticShift: true, tuning: { engineMode: 'rated' } });
    for (let tick = 0; tick < 600; tick++) world.step();
    globalThis.gc();
    const before = process.memoryUsage();
    const wasmBefore = memory.buffer.byteLength;
    const firstStep = counts.step;
    for (let tick = 0; tick < iterations; tick++) {
      const cycleTick = tick % (iterations / cycles);
      if (cycleTick < 3) {
        const survivors = ['driver', 'parked'].map(id => world.getVehicleSnapshot(id));
        if (cycleTick === 0) world.spawnVehicle('temporary', { spawn: { x: 30 } });
        if (cycleTick === 1) world.resetVehicle('temporary', { x: 35, z: -10 });
        if (cycleTick === 2) world.removeVehicle('temporary');
        for (const snapshot of survivors) assert.equal(world.getVehicleSnapshot(snapshot.id), snapshot);
        assert.equal(counts.step, firstStep + tick);
      }
      const frame = world.step({ driver: { gas: true } });
      for (const car of frame.vehicles) {
        assert([car.x, car.y, car.z, car.speed, ...car.wheelState.map(wheel => wheel.load)].every(Number.isFinite));
      }
    }
    assert.equal(counts.step - firstStep, iterations);
    assert.equal(world.tick, 600 + iterations);
    assert.equal(world.time - 5, 100);
    assert(world.getVehicleSnapshot('driver').distance > 100);
    assert(world.getVehicleSnapshot('parked').distance < 1);
    world.dispose();
    world.dispose();
    globalThis.gc();
    const after = process.memoryUsage();
    assert.equal(counts.createRigidBody, cycles + 2);
    assert.equal(counts.removeRigidBody, counts.createRigidBody);
    assert.equal(counts.createVehicleController, cycles + 2);
    assert.equal(counts.removeVehicleController, counts.createVehicleController);
    assert.equal(counts.free, 1);
    assert.equal(counts.freeQueue, 1);
    assert(after.heapUsed - before.heapUsed < 24 * 1024 ** 2, 'unexpected retained JavaScript heap after disposal');
    const wasmAfter = memory.buffer.byteLength;
    assert(wasmAfter - wasmBefore < 16 * 1024 ** 2, 'unexpected WASM page growth after actor churn');
    t.diagnostic(JSON.stringify({ iterations, cycles, simulatedSeconds: 100, counts,
      wasmBeforeBytes: wasmBefore, wasmAfterBytes: wasmAfter, heapDeltaBytes: after.heapUsed - before.heapUsed, rssDeltaBytes: after.rss - before.rss,
      arrayBuffersDeltaBytes: after.arrayBuffers - before.arrayBuffers }));
  } finally {
    world.dispose();
  }
});
