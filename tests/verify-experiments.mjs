import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { LAB_VEHICLE_DEFAULTS, RAPIER, SOLVER_SETTINGS, WHEEL_ORDER } from '../core.mjs';
import { TRACE_TOLERANCES, firstDivergentTick, runScenario, telemetryCsv, timestepConvergence, validateScenario } from '../experiments.mjs';

const load = async name => JSON.parse(await readFile(new URL(`../${name}`, import.meta.url), 'utf8'));
const fixtures = ['straight-line-acceleration', 'braking', 'constant-radius-cornering', 'suspension-bump-response',
  'two-vehicle-independent-control', 'isolated-actor-reset'];
const sources = Object.fromEntries(await Promise.all(fixtures.map(async id => [id, await load(`scenarios/${id}.json`)])));
const schema = await load('schemas/scenario-v1.schema.json');
assert.deepEqual(Object.keys(schema.$defs.tuning.properties).sort(), Object.keys(LAB_VEHICLE_DEFAULTS).sort());

for (const [id, source] of Object.entries(sources)) assert.equal(validateScenario(source).id, id);
const straight = sources['straight-line-acceleration'];
const result = await runScenario(straight, { recordTelemetry: true });
const repeated = await runScenario(straight);
assert.equal(result.checksum, repeated.checksum, 'Independent worlds must reproduce the checksum.');
assert.deepEqual(result.trace, repeated.trace, 'Recording must not change any sampled physics state.');
assert.equal(repeated.telemetry, null);
assert.equal(result.manifest.engineVersion, (await load('package.json')).version);
assert.equal(result.manifest.rapierVersion, RAPIER.version());
assert.equal(result.manifest.runtime.version, process.version);
assert.deepEqual(result.manifest.platform, { os: process.platform, arch: process.arch });
assert.equal(result.manifest.tickHz, straight.tickHz);
assert.deepEqual(result.manifest.solverSettings, SOLVER_SETTINGS);
assert.match(result.manifest.actors[0].geometryHash, /^[0-9a-f]{64}$/);
assert.match(result.manifest.actors[0].tuningHash, /^[0-9a-f]{64}$/);
assert.notEqual(result.manifest.actors[0].geometryHash, result.manifest.actors[0].tuningHash);
assert.equal(result.trace.length, straight.durationTicks);
assert(result.trace.at(-1).vehicles[0].speed > 20);
assert(result.trace.at(-1).vehicles[0].gear >= 2);

const jsonTelemetry = JSON.parse(JSON.stringify(result.telemetry));
assert.deepEqual(result.manifest.telemetryUnits, jsonTelemetry.units);
assert.equal(jsonTelemetry.vehicles.length, straight.durationTicks);
assert.equal(jsonTelemetry.wheels.length, straight.durationTicks * WHEEL_ORDER.length);
assert.equal(jsonTelemetry.units.vehicles.speedMps, 'm/s');
assert.equal(jsonTelemetry.units.wheels.loadN, 'N');
assert.equal(jsonTelemetry.units.wheels.slipRatio, '1');
assert.deepEqual(jsonTelemetry.wheels.slice(0, 4).map(wheel => wheel.wheelId), WHEEL_ORDER);
assert(jsonTelemetry.wheels.some(wheel => wheel.slipAngleRad === null));
for (const table of ['vehicles', 'wheels']) {
  const [header, ...rows] = telemetryCsv(result.telemetry, table).trimEnd().split('\n');
  const columns = Object.keys(jsonTelemetry.units[table]);
  assert.equal(header, columns.join(','));
  assert.equal(rows.length, jsonTelemetry[table].length);
  rows.forEach((row, i) => assert.equal(row, columns.map(column => jsonTelemetry[table][i][column] ?? '').join(',')));
}
for (const [index, row] of jsonTelemetry.vehicles.entries()) {
  const wheels = jsonTelemetry.wheels.slice(index * 4, index * 4 + 4);
  assert(wheels.every(wheel => wheel.tick === row.tick && wheel.actorId === row.actorId && wheel.timeS === row.timeS));
}

const modified = structuredClone(straight);
modified.timeline[0].tick += 2;
const delayed = await runScenario(modified);
assert.notEqual(delayed.checksum, result.checksum);
assert.deepEqual(firstDivergentTick(result.trace, delayed.trace, TRACE_TOLERANCES),
  { tick: 121, path: 'inputs.car.gas', expected: true, actual: false });
const perturbation = structuredClone(result.trace);
perturbation[40].vehicles[0].x += .0001;
assert.equal(firstDivergentTick(result.trace, perturbation).tick, 41);
assert.equal(firstDivergentTick(result.trace, perturbation, TRACE_TOLERANCES), null);
perturbation[40].vehicles[0].x += .005;
const divergence = firstDivergentTick(result.trace, perturbation, TRACE_TOLERANCES);
assert.equal(divergence.path, 'vehicles.0.x');
assert.equal(divergence.tolerance, .002);
assert.equal(firstDivergentTick(result.trace, result.trace.slice(0, -1)).tick, 1080);

const nativeCreateCollider = RAPIER.World.prototype.createCollider;
const nativeStep = RAPIER.World.prototype.step;
let nativeCalls = 0;
RAPIER.World.prototype.createCollider = function (...args) { nativeCalls++; return nativeCreateCollider.apply(this, args); };
RAPIER.World.prototype.step = function (...args) { nativeCalls++; return nativeStep.apply(this, args); };
try {
  const invalid = [
    [{ ...straight, schemaVersion: 2 }, /version/],
    [{ ...straight, actors: [straight.actors[0], straight.actors[0]] }, /Duplicate/],
    [{ ...straight, timeline: [{ ...straight.timeline[0], actorId: 'missing' }] }, /unknown actor/],
    [{ ...straight, timeline: [{ ...straight.timeline[0], tick: straight.durationTicks }] }, /tick/],
    [{ ...straight, timeline: [straight.timeline[0], straight.timeline[0]] }, /duplicates/],
    [{ ...straight, timeline: [straight.timeline[0], { ...straight.timeline[0], tick: 0 }] }, /ordered/],
    [{ ...straight, timeline: [{ ...straight.timeline[0], input: { turn: 2 } }] }, /turn/],
    [{ ...straight, actors: [{ id: 'car', tuning: { frontSpring: -1 } }] }, /frontSpring/],
    [{ ...straight, actors: [{ id: 'car', geometry: { schemaVersion: 2 } }] }, /geometry/],
    [{ ...straight, actors: [{ id: 'car', geometry: { ...validateScenario(straight).actors[0].geometry, frontArea: null } }] }, /geometry/],
    [{ ...straight, terrain: [{ shape: 'trimesh', verticesM: [0, 0, 0, 1, 0, 0, 2, 0, 0], indices: [0, 1, 2] }] }, /degenerate/],
  ];
  for (const [source, message] of invalid) await assert.rejects(runScenario(source), message);
  await assert.rejects(timestepConvergence({ ...straight, timeline: [{ ...straight.timeline[0], tick: 121 }] }), /grid/);
  assert.equal(nativeCalls, 0, 'Invalid scenarios must fail before creating terrain or stepping.');
} finally {
  RAPIER.World.prototype.createCollider = nativeCreateCollider;
  RAPIER.World.prototype.step = nativeStep;
}

const braking = await runScenario(sources.braking);
assert(braking.trace[719].vehicles[0].speed > 15 && braking.trace.at(-1).vehicles[0].speed < 5);
assert(braking.trace.slice(720).some(frame => frame.vehicles[0].wheelState[0].slipRatio < -.05));

const cornering = await runScenario(sources['constant-radius-cornering']);
function radiusFromWindow(start, end) {
  const a = cornering.trace[start - 1].vehicles[0], b = cornering.trace[end - 1].vehicles[0];
  return (b.distance - a.distance) / Math.abs(b.yaw - a.yaw);
}
const firstRadius = radiusFromWindow(900, 1080), secondRadius = radiusFromWindow(1080, 1320);
assert(firstRadius > 10 && Math.abs(firstRadius - secondRadius) < .2, `${firstRadius}, ${secondRadius}`);

const bump = await runScenario(sources['suspension-bump-response']);
const loadInPass = Math.max(...bump.trace.slice(240, 540).flatMap(frame => frame.vehicles[0].wheelState.map(wheel => wheel.load)));
assert(loadInPass > 6000 && bump.trace.at(-1).vehicles[0].z < -5);

const two = await runScenario(sources['two-vehicle-independent-control'], { recordTelemetry: true });
assert(two.trace[239].vehicles[0].speed > 2 && Math.abs(two.trace[239].vehicles[1].speed) < .1);
assert(two.trace.at(-1).vehicles[0].speed < two.trace.at(-1).vehicles[1].speed);
assert.deepEqual(two.telemetry.vehicles.slice(-2).map(row => [row.tick, row.actorId]), [[600, 'first'], [600, 'second']]);
assert.deepEqual(two.telemetry.wheels.slice(-4).map(row => [row.tick, row.actorId, row.wheelId]),
  WHEEL_ORDER.map(wheel => [600, 'second', wheel]));

const resetting = sources['isolated-actor-reset'];
const reset = await runScenario(resetting);
const noReset = await runScenario({ ...resetting, timeline: resetting.timeline.filter(event => event.type !== 'reset') });
assert.equal(reset.trace[360].resets[0].actorId, 'reset-car');
assert(reset.trace[360].vehicles[0].distance < .01 && noReset.trace[360].vehicles[0].distance > 5);
for (const [i, frame] of reset.trace.entries()) assert.deepEqual(frame.vehicles[1], noReset.trace[i].vehicles[1]);

const convergence = await timestepConvergence(straight);
assert.equal(convergence.durationS, 9);
assert.deepEqual(convergence.runs.map(run => [run.tickHz, run.ticks, run.durationS]), [[60, 540, 9], [120, 1080, 9], [240, 2160, 9]]);
assert.equal(convergence.runs[1].checksum, result.checksum);
assert(convergence.comparisons.every(({ maxDelta }) => Object.values(maxDelta).every(Number.isFinite)));
console.log('Experiments passed: six scenarios, replay, recorder parity, validation, first divergent tick, and convergence.');
