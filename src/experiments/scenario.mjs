import { validateVehicleTuning, validateVehicleInput } from '../shared/vehicle-controls.mjs';
import { createVehicleGeometry, GEOMETRY_VERSION } from '../shared/vehicle-geometry.mjs';

export const SCENARIO_VERSION = 1;
const ID = /^[A-Za-z0-9][A-Za-z0-9_-]{0,79}$/;
const MAX_TICK_HZ = 1000;
const MAX_ACTOR_TICKS = 40000;
const MAX_ACTORS = 32;
const MAX_TERRAIN = 256;
const MAX_TERRAIN_COORDINATES = 180000;
const MAX_TERRAIN_INDICES = 180000;
const MAX_EVENTS = 10000;
const neutralInput = Object.freeze({ gas: false, brake: false, turn: 0, handbrake: false });

function object(value, fields, path) {
  if (!value || typeof value !== 'object' || ![null, Object.prototype].includes(Object.getPrototypeOf(value))) throw new TypeError(`${path} must be an object.`);
  for (const key of Object.keys(value)) {
    if (!fields.includes(key)) throw new TypeError(`${path}.${key} is not supported.`);
  }
  return value;
}

function finite(value, path) {
  if (!Number.isFinite(value) || !Number.isFinite(Math.fround(value))) throw new TypeError(`${path} must be finite.`);
  return value === 0 ? 0 : value;
}

function integer(value, min, max, path) {
  if (!Number.isSafeInteger(value) || value < min || value > max) throw new RangeError(`${path} must be an integer in [${min}, ${max}].`);
  return value;
}

function id(value, path) {
  if (typeof value !== 'string' || !ID.test(value)) throw new TypeError(`${path} must be a stable identifier.`);
  return value;
}

function list(value, path, min, max) {
  if (!Array.isArray(value) || value.length < min) throw new TypeError(`${path} must be an array with at least ${min} entries.`);
  if (value.length > max) throw new RangeError(`${path} is limited to ${max} entries.`);
  return value;
}

function vector(value, path) {
  if (!Array.isArray(value) || value.length !== 3) throw new TypeError(`${path} must contain three coordinates.`);
  return Array.from(value, (component, i) => finite(component, `${path}[${i}]`));
}

function spawn(value, path) {
  object(value, ['x', 'y', 'z', 'yaw'], path);
  return Object.fromEntries(['x', 'y', 'z', 'yaw'].map(key => [key, finite(value[key] === undefined ? 0 : value[key], `${path}.${key}`)]));
}

function terrain(value, i, budget) {
  const path = `terrain[${i}]`;
  if (value?.shape !== 'box' && value?.shape !== 'trimesh') throw new TypeError(`${path}.shape must be box or trimesh.`);
  const box = value.shape === 'box';
  const fields = box ? ['halfExtentsM'] : ['verticesM', 'indices'];
  object(value, ['shape', 'translationM', 'surface', 'friction', ...fields], path);
  const translationM = vector(value.translationM === undefined ? [0, 0, 0] : value.translationM, `${path}.translationM`);
  const surface = value.surface === undefined ? 'paved' : value.surface;
  if (surface !== 'paved' && surface !== 'dirt') throw new RangeError(`${path}.surface must be paved or dirt.`);
  const descriptor = { shape: value.shape, translationM, surface };
  if (value.friction !== undefined) {
    descriptor.friction = finite(value.friction, `${path}.friction`);
    if (value.friction < 0) throw new RangeError(`${path}.friction must be nonnegative.`);
  }
  if (box) {
    const halfExtentsM = vector(value.halfExtentsM, `${path}.halfExtentsM`);
    if (halfExtentsM.some(component => Math.fround(component) <= 0)) throw new RangeError(`${path}.halfExtentsM must be positive.`);
    return { ...descriptor, halfExtentsM };
  }
  const coordinates = list(value.verticesM, `${path}.verticesM`, 9, budget.coordinates);
  const triangleIndices = list(value.indices, `${path}.indices`, 3, budget.indices);
  budget.coordinates -= coordinates.length;
  budget.indices -= triangleIndices.length;
  if (coordinates.length % 3 || triangleIndices.length % 3) throw new TypeError(`${path} needs XYZ vertices and index triples.`);
  const verticesM = Array.from(coordinates, (v, j) => finite(v, `${path}.verticesM[${j}]`));
  const indices = Array.from(triangleIndices, (v, j) => integer(v, 0, verticesM.length / 3 - 1, `${path}.indices[${j}]`));
  const points = Float32Array.from(verticesM);
  for (let j = 0; j < indices.length; j += 3) {
    const a = indices[j] * 3, b = indices[j + 1] * 3, c = indices[j + 2] * 3;
    const [ux, uy, uz] = [0, 1, 2].map(k => points[b + k] - points[a + k]);
    const [vx, vy, vz] = [0, 1, 2].map(k => points[c + k] - points[a + k]);
    if (ux * vy === uy * vx && uy * vz === uz * vy && uz * vx === ux * vz) {
      throw new RangeError(`${path} has a degenerate triangle at index ${j / 3}.`);
    }
  }
  return { ...descriptor, verticesM, indices };
}

/** Validate and resolve every fixture field before allocating a simulation world. */
export function validateScenario(source) {
  object(source, ['schemaVersion', 'id', 'tickHz', 'durationTicks', 'terrain', 'actors', 'timeline'], 'scenario');
  if (source.schemaVersion !== SCENARIO_VERSION) throw new RangeError(`Unsupported scenario version: ${source.schemaVersion}`);
  const scenarioId = id(source.id, 'scenario.id');
  const tickHz = integer(source.tickHz, 1, MAX_TICK_HZ, 'tickHz');
  const actorSources = list(source.actors, 'actors', 1, MAX_ACTORS);
  const durationTicks = integer(source.durationTicks, 1, Math.floor(MAX_ACTOR_TICKS / actorSources.length), 'durationTicks');
  const terrainSources = list(source.terrain, 'terrain', 0, MAX_TERRAIN);
  const timelineSources = list(source.timeline, 'timeline', 0, MAX_EVENTS);
  const actorsById = new Set();
  const actors = Array.from(actorSources, (value, i) => {
    const path = `actors[${i}]`;
    object(value, ['id', 'spawn', 'geometry', 'tuning', 'automaticShift'], path);
    const actorId = id(value.id, `${path}.id`);
    if (actorsById.has(actorId)) throw new RangeError(`Duplicate actor ID: ${actorId}`);
    actorsById.add(actorId);
    const automaticShift = value.automaticShift === undefined ? true : value.automaticShift;
    if (typeof automaticShift !== 'boolean') throw new TypeError(`${path}.automaticShift must be a boolean.`);
    if (value.geometry !== undefined && value.geometry?.schemaVersion !== GEOMETRY_VERSION) {
      throw new TypeError(`${path}.geometry must use vehicle geometry version ${GEOMETRY_VERSION}.`);
    }
    return { id: actorId, spawn: spawn(value.spawn === undefined ? {} : value.spawn, `${path}.spawn`),
      geometry: createVehicleGeometry(value.geometry), tuning: validateVehicleTuning(value.tuning === undefined ? {} : value.tuning, `${path}.tuning`), automaticShift };
  });
  const keys = new Set();
  let previousTick = 0;
  const timeline = Array.from(timelineSources, (event, i) => {
    const path = `timeline[${i}]`;
    const type = event?.type;
    if (type !== 'input' && type !== 'reset') throw new TypeError(`${path}.type must be input or reset.`);
    object(event, ['tick', 'actorId', 'type', type === 'input' ? 'input' : 'spawn'], path);
    const tick = integer(event.tick, 0, durationTicks - 1, `${path}.tick`);
    if (tick < previousTick) throw new RangeError('Timeline must be ordered by tick.');
    previousTick = tick;
    const actorId = id(event.actorId, `${path}.actorId`);
    if (!actorsById.has(actorId)) throw new RangeError(`${path} refers to unknown actor ${actorId}.`);
    const key = `${tick}:${actorId}:${type}`;
    if (keys.has(key)) throw new RangeError(`${path} duplicates a ${type} event for ${actorId} at tick ${tick}.`);
    keys.add(key);
    if (type === 'input') {
      if (event.input === undefined) throw new TypeError(`${path}.input is required.`);
      return { tick, actorId, type, input: { ...neutralInput, ...validateVehicleInput(event.input, `${path}.input`) } };
    }
    return event.spawn === undefined ? { tick, actorId, type } : { tick, actorId, type, spawn: spawn(event.spawn, `${path}.spawn`) };
  });
  const budget = { coordinates: MAX_TERRAIN_COORDINATES, indices: MAX_TERRAIN_INDICES };
  return { schemaVersion: SCENARIO_VERSION, id: scenarioId, tickHz, durationTicks,
    terrain: Array.from(terrainSources, (value, i) => terrain(value, i, budget)), actors, timeline };
}

export function initialScenarioInputs(actors) {
  return Object.fromEntries(actors.map(({ id: actorId }) => [actorId, neutralInput]));
}
