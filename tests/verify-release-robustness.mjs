import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtemp, readFile, rm, truncate, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import {
  CAR, LabVehicleDynamics, PhysicsVehicle, RAPIER, createSimulationWorld, createVehicleGeometry, createWorld,
} from '../core.mjs';
import { firstDivergentTick, runScenario, timestepConvergence, validateScenario } from '../experiments.mjs';

const fixture = JSON.parse(await readFile(new URL('../scenarios/straight-line-acceleration.json', import.meta.url)));
const change = edit => { const source = structuredClone(fixture); edit(source); return source; };

test('malformed fixtures reject invalid shapes, degenerate terrain and ambiguous commands', () => {
  for (const [edit, error] of [
    [s => { s.actors = new Array(1); }, /actors\[0\]/],
    [s => { s.tuning = {}; }, /unsupported|not supported/],
    [s => { s.actors[0].spawn = new Date(); }, /spawn must be an object/],
    [s => { s.actors[0].spawn = { z: 1e200 }; }, /finite/],
    [s => { s.actors[0].tuning = { engineMode: 'manual' }; }, /supported choice/],
    [s => { s.timeline[0].input = { gas: 'yes' }; }, /boolean/],
    [s => { delete s.timeline[0].input; }, /required/],
    [s => { s.timeline[0].input = { gear: 1.5 }; }, /integer/],
    [s => { s.timeline[0].input = { turn: NaN }; }, /turn/],
    [s => { s.timeline.push(s.timeline[0]); }, /duplicates/],
    [s => { s.terrain = [{ shape: 'trimesh', verticesM: [0, 0, 0, 1, 0, 0, 2, 0, 0], indices: [0, 1, 2] }]; }, /degenerate/],
  ]) assert.throws(() => validateScenario(change(edit)), error);
});

test('scenario budgets reject oversized lengths before reading entries or creating a world', async (t) => {
  const nativeStep = t.mock.method(RAPIER.World.prototype, 'step');
  const oversized = length => {
    const array = new Array(length);
    Object.defineProperty(array, 0, { get() { assert.fail('oversized array was visited'); } });
    return array;
  };
  for (const [source, error] of [
    [{ ...fixture, id: 'a'.repeat(81) }, /identifier/],
    [{ ...fixture, tickHz: 1001 }, /tickHz/],
    [{ ...fixture, durationTicks: 40001 }, /durationTicks/],
    [{ ...fixture, durationTicks: 20001, actors: [{ id: 'a' }, { id: 'b' }] }, /durationTicks/],
    [{ ...fixture, actors: oversized(33) }, /actors/],
    [{ ...fixture, terrain: oversized(257) }, /terrain/],
    [{ ...fixture, timeline: oversized(10001) }, /timeline/],
    [{ ...fixture, terrain: [{ shape: 'trimesh', verticesM: oversized(180001), indices: [] }] }, /verticesM/],
  ]) await assert.rejects(runScenario(source), error);
  const triangle = { shape: 'trimesh', verticesM: [0, 0, 0, 1, 0, 0, 0, 0, 1], indices: [0, 1, 2] };
  const first = { ...triangle, indices: Array.from({ length: 179997 }, (_, i) => i % 3) };
  await assert.rejects(runScenario({ ...fixture, terrain: [first, { ...triangle, indices: [0, 1, 2, 0, 1, 2] }] }), /indices is limited/);
  await assert.rejects(timestepConvergence({ ...fixture, durationTicks: 22000 }), /durationTicks/);
  assert.equal(nativeStep.mock.callCount(), 0);
  assert.equal(validateScenario({ ...fixture, durationTicks: 40000 }).durationTicks, 40000);
});

test('oversized collider and wheel arch geometry are rejected before copy', () => {
  assert.throws(() => createVehicleGeometry({ ...CAR, chassisColliders: Array(17) }), /16 hulls/);
  assert.throws(() => createVehicleGeometry({ ...CAR, chassisColliders: [{ type: 'roundedConvexHull', pointsM: Array(771) }] }), /256 points/);
  const geometry = createVehicleGeometry();
  geometry.wheels[0].archLengths = Array(363);
  assert.throws(() => createVehicleGeometry(geometry), /361 samples/);
});

test('scenario CLI rejects malformed, oversized and non-file inputs without starting a run', async () => {
  const path = await mkdtemp(join(tmpdir(), 'drivephysicslab-input-'));
  try {
    const source = join(path, 'scenario.json');
    await writeFile(source, '{invalid');
    const run = (...args) => {
      const result = spawnSync(process.execPath, ['scripts/run-scenario.mjs', ...args], { encoding: 'utf8', timeout: 10000 });
      assert.ifError(result.error);
      assert.equal(result.status, 1);
      assert.equal(result.stdout, '');
      return result.stderr;
    };
    assert.match(run(source), /JSON|property name/);
    await truncate(source, 2 * 1024 ** 2 + 1);
    assert.match(run(source), /2097152 bytes/);
    assert.match(run(path), /regular file|EISDIR|EPERM|EACCES/);
    const reference = join(path, 'trace.json');
    await writeFile(source, JSON.stringify(fixture));
    await writeFile(reference, '');
    await truncate(reference, 128 * 1024 ** 2 + 1);
    assert.match(run(source, '--compare', reference), /134217728 bytes/);
  } finally {
    await rm(path, { recursive: true, force: true });
  }
});

test('trace comparison rejects malformed traces and invalid tolerance overrides', () => {
  assert.throws(() => firstDivergentTick({}, []), /two arrays/);
  assert.throws(() => firstDivergentTick([], [], { speed: Infinity }), /finite and nonnegative/);
  assert.throws(() => firstDivergentTick([], [], { speed: -0.1 }), /finite and nonnegative/);
  const a = {}, b = {};
  a.loop = a;
  b.loop = b;
  assert.throws(() => firstDivergentTick([a], [b]), /nesting depth/);
});

test('managed invalid input leaves all actors and tick unchanged', async (t) => {
  const world = await createSimulationWorld();
  try {
    const a = world.spawnVehicle('a');
    const b = world.spawnVehicle('b', { spawn: { x: 5 } });
    const body = t.mock.method(RAPIER.World.prototype, 'createRigidBody');
    assert.throws(() => world.spawnVehicle('c', { tuning: { frontSpring: Infinity } }), /finite/);
    assert.throws(() => world.spawnVehicle('c', { tuning: { rollAssist: 2 } }), /supported range/);
    assert.throws(() => world.spawnVehicle('c', { spawn: { z: 1e200 } }), /finite/);
    assert.equal(body.mock.callCount(), 0);
    for (const bad of [null, new Map(), { turn: Infinity }, { gear: 7 }, { gas: 'yes' }, { driveScale: -1 }]) {
      assert.throws(() => world.step({ a: { gas: true }, b: bad }), /Input for b/);
    }
    assert.throws(() => world.resetVehicle('a', { x: NaN }), /finite/);
    assert.equal(world.tick, 0);
    assert.equal(world.getVehicleSnapshot('a'), a);
    assert.equal(world.getVehicleSnapshot('b'), b);
    assert.equal(world.step().tick, 1);
  } finally {
    world.dispose();
  }
});

test('failed actor construction rolls back native state and permits retry with the same ID', async (t) => {
  const world = await createSimulationWorld();
  try {
    const survivor = world.spawnVehicle('survivor');
    const removeBody = t.mock.method(RAPIER.World.prototype, 'removeRigidBody');
    const original = RAPIER.World.prototype.createCollider;
    let calls = 0;
    const failOnce = t.mock.method(RAPIER.World.prototype, 'createCollider', function (...args) {
      if (++calls === 2) throw new Error('injected collider allocation error');
      return original.apply(this, args);
    });
    assert.throws(() => world.spawnVehicle('retry'), /injected collider allocation error/);
    assert.equal(removeBody.mock.callCount(), 1);
    assert.equal(world.getVehicleSnapshot('survivor'), survivor);
    assert.equal(world.tick, 0);
    failOnce.mock.restore();
    assert.equal(world.spawnVehicle('retry', { spawn: { x: 5 } }).id, 'retry');
  } finally {
    world.dispose();
  }
});

test('legacy step rejects invalid frame durations and legacy dispose is idempotent', async (t) => {
  (await createSimulationWorld()).dispose();
  const world = createWorld();
  try {
    const vehicle = new PhysicsVehicle(world, { x: 0, z: 0 }, { dynamics: new LabVehicleDynamics(CAR) });
    const step = t.mock.method(world, 'step');
    const remove = t.mock.method(world, 'removeRigidBody');
    for (const invalid of [0, -1, NaN, Infinity, 5.01]) assert.throws(() => vehicle.step(invalid), /dt/);
    assert.equal(step.mock.callCount(), 0);
    vehicle.step(1 / 120);
    vehicle.dispose();
    vehicle.dispose();
    assert.equal(step.mock.callCount(), 1);
    assert.equal(remove.mock.callCount(), 1);
    assert.throws(() => vehicle.step(1 / 120), /disposed/);
    assert.throws(() => vehicle.reset({ x: 0, z: 0 }), /disposed/);
    assert.throws(() => vehicle.setVelocity({ x: 0, y: 0, z: 0 }), /disposed/);
  } finally {
    world.free();
  }
});
