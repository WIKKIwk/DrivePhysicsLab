import { runScenario } from './runner.mjs';
import { validateScenario } from './scenario.mjs';

// Same physical units and limits as the legacy reference checks where they
// overlap. Instrumentation, commands, counts and gear changes stay exact.
export const TRACE_TOLERANCES = Object.freeze({
  x: .002, y: .001, z: .002, speed: .002, sideSpeed: .002, distance: .002,
  yaw: .0002, pitch: .0002, roll: .0002, steer: .0001,
  rotation: .0002, velocity: .002,
  acceleration: .03, driveScale: .00001, collision: .002, impact: .002, forceN: 5,
  length: .0005, load: 3, damperForce: 3, omega: .3 * Math.PI / 30,
  steering: .0001, slipRatio: .003, slipAngle: .002, longitudinalForce: 5, lateralForce: 5,
});

function differingField(expected, actual, tolerances, path) {
  if (expected === actual) return null;
  const describe = () => ({ path: path.join('.'), expected, actual });
  if (path.length > 12) throw new TypeError('Trace exceeds its supported nesting depth.');
  if (typeof expected === 'number' && typeof actual === 'number') {
    const property = path.at(-1), parent = path.at(-2);
    const numericField = parent === 'rotation' || parent === 'velocity' ? parent : property;
    const tolerance = path[0] === 'vehicles' || path[0] === 'collisions' ? tolerances[numericField] ?? 0 : 0;
    const delta = Math.abs(expected - actual);
    return Number.isFinite(delta) && delta <= tolerance ? null : { ...describe(), delta, tolerance };
  }
  if (!expected || !actual || typeof expected !== 'object' || typeof actual !== 'object' ||
      Array.isArray(expected) !== Array.isArray(actual)) return describe();
  if (Array.isArray(expected) && expected.length !== actual.length) {
    return { path: [...path, 'length'].join('.'), expected: expected.length, actual: actual.length };
  }
  for (const key of new Set([...Object.keys(expected), ...Object.keys(actual)])) {
    const difference = differingField(expected[key], actual[key], tolerances, [...path, key]);
    if (difference) return difference;
  }
  return null;
}

/** Compare post-tick traces, using exact comparison unless tolerances are supplied. */
export function firstDivergentTick(expected, actual, tolerances = {}) {
  if (!Array.isArray(expected) || !Array.isArray(actual)) throw new TypeError('Trace comparison requires two arrays.');
  for (const [field, limit] of Object.entries(tolerances)) {
    if (!Number.isFinite(limit) || limit < 0) throw new RangeError(`Tolerance for ${field} must be finite and nonnegative.`);
  }
  for (let i = 0; i < Math.max(expected.length, actual.length); i++) {
    const difference = differingField(expected[i], actual[i], tolerances, []);
    if (difference) return { tick: expected[i]?.tick ?? actual[i]?.tick ?? i + 1, ...difference };
  }
  return null;
}

function atRate(scenario, tickHz) {
  const convert = tick => {
    const scaled = tick * tickHz / scenario.tickHz;
    if (!Number.isSafeInteger(scaled)) throw new RangeError(`Tick ${tick} at ${scenario.tickHz} Hz is not on the ${tickHz} Hz grid.`);
    return scaled;
  };
  return { ...scenario, tickHz, durationTicks: convert(scenario.durationTicks),
    timeline: scenario.timeline.map(event => ({ ...event, tick: convert(event.tick) })) };
}

function deviation(coarse, fine, ratio) {
  const max = { positionM: 0, speedMps: 0, wheelLoadN: 0 };
  for (const [index, frame] of coarse.entries()) {
    const reference = fine[(index + 1) * ratio - 1];
    for (const [i, car] of frame.vehicles.entries()) {
      const other = reference.vehicles[i];
      max.positionM = Math.max(max.positionM, Math.hypot(car.x - other.x, car.y - other.y, car.z - other.z));
      max.speedMps = Math.max(max.speedMps, Math.abs(car.speed - other.speed));
      for (const [wheel, state] of car.wheelState.entries()) {
        max.wheelLoadN = Math.max(max.wheelLoadN, Math.abs(state.load - other.wheelState[wheel].load));
      }
    }
  }
  return max;
}

/** Compare at shared physical times. A finer simulation is not empirical ground truth. */
export async function timestepConvergence(source) {
  const scenario = validateScenario(source);
  // Construct all variants first so unaligned durations or commands fail before any run.
  const variants = [60, 120, 240].map(tickHz => atRate(scenario, tickHz));
  for (const variant of variants) validateScenario(variant);
  const [low, medium, high] = await Promise.all(variants.map(variant => runScenario(variant)));
  return { scenarioId: scenario.id, durationS: scenario.durationTicks / scenario.tickHz,
    runs: [low, medium, high].map(({ manifest, checksum }) => ({ tickHz: manifest.tickHz, ticks: manifest.durationTicks,
      durationS: manifest.durationS, checksum })),
    comparisons: [{ coarseHz: 60, fineHz: 120, maxDelta: deviation(low.trace, medium.trace, 2) },
      { coarseHz: 120, fineHz: 240, maxDelta: deviation(medium.trace, high.trace, 2) }],
  };
}
