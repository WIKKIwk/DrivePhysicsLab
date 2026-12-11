import assert from 'node:assert/strict';
import { cp, mkdir, mkdtemp, rm } from 'node:fs/promises';
import { execFileSync } from 'node:child_process';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { CAR, RAPIER, WHEEL_ORDER, createSimulationWorld, createVehicleGeometry } from '../core.mjs';

const geometry = createVehicleGeometry(CAR);
assert.deepEqual(createVehicleGeometry(JSON.parse(JSON.stringify(geometry))), geometry);
assert.deepEqual(geometry.wheels.map(wheel => wheel.id), WHEEL_ORDER);
assert.equal(Object.hasOwn(geometry, 'mass'), false, 'Mass is a tuning parameter.');
assert(geometry.wheels.every(wheel => wheel.y === 0 && wheel.width > 0 && wheel.radius === CAR.radius));

const world = await createSimulationWorld();
const nativeCreateBody = RAPIER.World.prototype.createRigidBody;
let creates = 0;
RAPIER.World.prototype.createRigidBody = function (...args) {
  creates++;
  return nativeCreateBody.apply(this, args);
};
try {
  const malformed = [
    { ...geometry, schemaVersion: 50 },
    { ...geometry, wheelbase: Number.NaN },
    { ...geometry, wheels: [...geometry.wheels].reverse() },
    { ...geometry, frontArea: -1 },
    { ...geometry, wheels: [{ ...geometry.wheels[0], archLengths: [0, .2] }, ...geometry.wheels.slice(1)] },
    { ...geometry, chassisColliders: [{ type: 'roundedConvexHull', radiusM: .02, pointsM: Array(12).fill(1) }] },
  ];
  for (const invalid of malformed) assert.throws(() => world.spawnVehicle('car', { geometry: invalid }), /geometry|wheel|Area|arch|volume/i);
  assert.equal(creates, 0);
  assert.equal(world.tick, 0);
  world.spawnVehicle('car', { geometry });
  assert.equal(creates, 1);
} finally {
  RAPIER.World.prototype.createRigidBody = nativeCreateBody;
  world.dispose();
}

// Exercise actual ESM loading from a package that physically lacks Three.js,
// its vendored modules and node_modules. Rapier's WASM is embedded in its module.
const isolated = await mkdtemp(join(tmpdir(), 'drive-physics-core-'));
try {
  const root = new URL('../', import.meta.url);
  await cp(new URL('core.mjs', root), join(isolated, 'core.mjs'));
  await cp(new URL('src/', root), join(isolated, 'src'), { recursive: true,
    filter: file => !file.includes('node_modules') });
  const rapier = 'vendor/rapier/dist';
  await mkdir(join(isolated, rapier), { recursive: true });
  await cp(new URL(`${rapier}/rapier.mjs`, root), join(isolated, rapier, 'rapier.mjs'));
  execFileSync(process.execPath, ['--input-type=module', '-e', `
    import assert from 'node:assert/strict';
    import { RAPIER, createSimulationWorld } from './core.mjs';
    const collider = RAPIER.ColliderDesc.cuboid(20, .2, 20).setTranslation(0, -.2, 0);
    const world = await createSimulationWorld({ terrain: [{ collider }] });
    world.spawnVehicle('headless', { automaticShift: true });
    for (let i = 0; i < 120; i++) world.step({ headless: { gas: true } });
    assert.equal(world.tick, 120);
    assert.equal(world.getVehicleSnapshot('headless').gear, 1);
    assert.equal(world.getVehicleSnapshot('headless').grounded, 4);
    world.dispose();
  `], { cwd: isolated, stdio: 'inherit' });
} finally {
  await rm(isolated, { recursive: true, force: true });
}

console.log('Core passed: no Three.js installation, geometry round trip, invalid geometry rejected before body creation.');
