import assert from 'node:assert/strict';
import Ajv2020 from 'ajv/dist/2020.js';
import { createVehicleGeometry } from '../core.mjs';

export function compileScenarioSchema(scenarioSchema, vehicleSchema) {
  // Several schema conditions constrain values whose type is declared elsewhere.
  return new Ajv2020({ strictTypes: false }).addSchema(vehicleSchema).compile(scenarioSchema);
}

export function assertMatchesScenarioSchema(validate, source, name) {
  assert(validate(source), name + ': ' + JSON.stringify(validate.errors));
}

export function withExplicitGeometry(source) {
  return {
    ...source,
    actors: source.actors.map((actor, index) => index === 0
      ? { ...actor, geometry: createVehicleGeometry() } : actor),
  };
}
