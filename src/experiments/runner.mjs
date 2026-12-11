import metadata from '../../package.json' with { type: 'json' };
import { RAPIER, SOLVER_SETTINGS, createSimulationWorld } from '../../core.mjs';
import { initialScenarioInputs, validateScenario } from './scenario.mjs';
import { createTelemetryRecorder } from './telemetry.mjs';

async function hashJson(value) {
  const json = JSON.stringify(value, (key, field) => {
    if (typeof field === 'number' && !Number.isFinite(field)) throw new RangeError(`Non-finite experiment field: ${key}`);
    return field;
  });
  const bytes = new TextEncoder().encode(json);
  const digest = await globalThis.crypto.subtle.digest('SHA-256', bytes);
  return Array.from(new Uint8Array(digest), byte => byte.toString(16).padStart(2, '0')).join('');
}

function runtimeInfo() {
  if (typeof process !== 'undefined' && process.versions?.node) {
    return { runtime: { name: 'node', version: process.version, v8: process.versions.v8 },
      platform: { os: process.platform, arch: process.arch } };
  }
  return { runtime: { name: 'browser', userAgent: navigator.userAgent },
    platform: { os: navigator.userAgentData?.platform ?? navigator.platform, arch: null } };
}

function collider({ shape, halfExtentsM, verticesM, indices, translationM, friction, surface }) {
  const desc = shape === 'box' ? RAPIER.ColliderDesc.cuboid(...halfExtentsM) :
    RAPIER.ColliderDesc.trimesh(Float32Array.from(verticesM), Uint32Array.from(indices));
  desc.setTranslation(...translationM);
  if (friction !== undefined) desc.setFriction(friction);
  return { collider: desc, surface };
}

export async function runScenario(source, { recordTelemetry = false } = {}) {
  return executeScenario(source, recordTelemetry);
}

// Internal CLI hook: writing a sample never advances physics until the sink settles.
export function runScenarioWithTelemetrySink(source, sink) {
  return executeScenario(source, false, sink);
}

async function executeScenario(source, recordTelemetry, sink) {
  const scenario = validateScenario(source);
  const { tickHz, durationTicks, timeline, actors } = scenario;
  const world = await createSimulationWorld({ tickHz, terrain: scenario.terrain.map(collider) });
  const recorder = recordTelemetry ? createTelemetryRecorder() : null;
  const telemetryUnits = recorder?.result.units ?? (sink ? createTelemetryRecorder().result.units : undefined);
  const trace = [];
  try {
    for (const actor of actors) world.spawnVehicle(actor.id, actor);
    const inputs = initialScenarioInputs(actors);
    let eventIndex = 0;
    for (let startTick = 0; startTick < durationTicks; startTick++) {
      const resets = [];
      while (eventIndex < timeline.length && timeline[eventIndex].tick === startTick) {
        const event = timeline[eventIndex++];
        if (event.type === 'reset') {
          world.resetVehicle(event.actorId, event.spawn);
          resets.push(event);
        } else {
          inputs[event.actorId] = event.input;
        }
      }
      const { tick, time, vehicles, collisions } = world.step(inputs);
      const frame = { tick, time, inputs: { ...inputs }, resets, vehicles, collisions };
      trace.push(frame);
      recorder?.record(frame);
      if (sink) {
        const sample = createTelemetryRecorder();
        sample.record(frame);
        await sink(sample.result);
      }
    }
  } finally {
    world.dispose();
  }
  const [checksum, scenarioHash, actorHashes] = await Promise.all([
    hashJson(trace), hashJson(scenario), Promise.all(actors.map(async actor => ({ id: actor.id,
      geometryHash: await hashJson(actor.geometry), tuningHash: await hashJson(actor.tuning), automaticShift: actor.automaticShift,
    }))),
  ]);
  return { checksum, manifest: { schemaVersion: 1, scenarioVersion: scenario.schemaVersion, scenarioId: scenario.id,
    scenarioHash, checksum, hashAlgorithm: 'SHA-256', engineVersion: metadata.version, rapierVersion: RAPIER.version(),
    ...runtimeInfo(), tickHz, tickSeconds: 1 / tickHz, durationTicks, durationS: durationTicks / tickHz,
    solverSettings: SOLVER_SETTINGS, actors: actorHashes, ...(telemetryUnits ? { telemetryUnits } : {}),
  }, trace, telemetry: recorder?.result ?? null };
}
