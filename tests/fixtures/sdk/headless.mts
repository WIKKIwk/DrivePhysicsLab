import { RAPIER, createSimulationWorld, createVehicleGeometry, initPhysics, type VehicleInput } from 'drive-physics-lab/core';
import { firstDivergentTick, runScenario, telemetryCsv, type Scenario } from 'drive-physics-lab/experiments';

const initialized = initPhysics();
if (initialized !== initPhysics()) throw new Error('WASM initialization must be shared.');
await initialized;
const input = { gas: true, turn: .1 } satisfies VehicleInput;
// @ts-expect-error Controls are typed; a gas flag is boolean.
const invalidInput: VehicleInput = { gas: 'yes' };
void invalidInput;
const world = await createSimulationWorld({ terrain: [
  { collider: RAPIER.ColliderDesc.cuboid(80, .2, 80).setTranslation(0, -.2, 0) },
] });
try {
  world.spawnVehicle('typed', { geometry: createVehicleGeometry(), automaticShift: true });
  if (world.step({ typed: input }).vehicles[0].id !== 'typed') throw new Error('Typed SDK step failed.');
} finally {
  world.dispose();
}

const scenario: Scenario = {
  schemaVersion: 1, id: 'clean-consumer', tickHz: 120, durationTicks: 300,
  terrain: [{ shape: 'box', halfExtentsM: [80, .2, 80], translationM: [0, -.2, 0] }],
  actors: [{ id: 'car' }],
  timeline: [{ tick: 120, actorId: 'car', type: 'input', input: { gas: true } }],
};
const result = await runScenario(scenario, { recordTelemetry: true });
const replay = await runScenario(scenario);
const csv = telemetryCsv(result.telemetry, 'wheels');
if (csv.trimEnd().split('\n').length !== 1201 || result.trace.at(-1)?.vehicles[0].grounded !== 4 ||
    firstDivergentTick(replay.trace, result.trace) !== null || result.checksum !== replay.checksum) {
  throw new Error('Packed headless runner, replay or telemetry failed.');
}
console.log(`Consumer A: headless Rapier ${RAPIER.version()}, ${result.telemetry.wheels.length} wheel rows, replay matches.`);
