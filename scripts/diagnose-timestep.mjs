import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { runScenario } from '../experiments.mjs';

const rates = [60, 120, 240, 480];
const load = async name => JSON.parse(await readFile(new URL(`../scenarios/${name}.json`, import.meta.url), 'utf8'));
const automatic = await load('straight-line-acceleration');
const fixedGear = await load('fixed-gear-acceleration');
const controllerOff = { ...automatic, id: 'controller-off', actors: automatic.actors.map(actor => ({ ...actor, automaticShift: false })) };

function atRate(source, tickHz) {
  const onGrid = tick => {
    const scaled = tick * tickHz / source.tickHz;
    assert(Number.isInteger(scaled), `Tick ${tick} cannot be represented at ${tickHz} Hz.`);
    return scaled;
  };
  return { ...source, tickHz, durationTicks: onGrid(source.durationTicks),
    timeline: source.timeline.map(event => ({ ...event, tick: onGrid(event.tick) })) };
}

function physical(frame) {
  const [car] = frame.vehicles;
  return { positionM: [car.x, car.y, car.z], velocityMps: Object.values(car.velocity), accelerationMps2: [car.event.acceleration],
    wheelRpm: car.wheelState.map(wheel => wheel.omega * 30 / Math.PI), wheelLoadN: car.wheelState.map(wheel => wheel.load),
    tireSlipRatio: car.wheelState.map(wheel => wheel.slipRatio) };
}

function residuals(coarse, fine) {
  const summaries = {};
  const samples = 9 * 60;
  // Both runs are sampled on the same 60 Hz physical-time grid. Vector RMS
  // uses the norm of the residual vector, including all four wheel channels.
  for (let sample = 1; sample <= samples; sample++) {
    const a = physical(coarse.trace[sample * coarse.manifest.tickHz / 60 - 1]);
    const b = physical(fine.trace[sample * fine.manifest.tickHz / 60 - 1]);
    for (const [name, values] of Object.entries(a)) {
      const residual = Math.hypot(...values.map((value, i) => value - b[name][i]));
      const metric = summaries[name] ??= { max: 0, squared: 0 };
      metric.max = Math.max(metric.max, residual);
      metric.squared += residual * residual;
    }
  }
  return Object.fromEntries(Object.entries(summaries).map(([name, { max, squared }]) => [name, { max, rms: Math.sqrt(squared / samples) }]));
}

function shiftMetrics(run) {
  const tickHz = run.manifest.tickHz;
  let previousGear = 0, previousScale = 1, interruption = null;
  const engagements = [], torqueInterruptions = [];
  for (const frame of run.trace) {
    // Snapshot commands apply to the next interval. Measure the command
    // actually applied during this one, rather than the displayed new gear.
    if (frame.tick > 1 && frame.inputs.car.gas && previousScale < 1) {
      interruption ??= { startS: (frame.tick - 1) / tickHz, ticks: 0, minScale: 1 };
      interruption.ticks++;
      interruption.minScale = Math.min(interruption.minScale, previousScale);
    } else if (interruption) {
      torqueInterruptions.push({ ...interruption, durationS: interruption.ticks / tickHz, endS: (frame.tick - 1) / tickHz });
      interruption = null;
    }
    const { gear, driveScale } = frame.vehicles[0];
    if (gear !== previousGear) engagements.push({ tick: frame.tick, nextIntervalStartsS: frame.tick / tickHz, from: previousGear, to: gear });
    previousScale = driveScale;
    previousGear = gear;
  }
  if (interruption) torqueInterruptions.push({ ...interruption, durationS: interruption.ticks / tickHz, endS: run.manifest.durationS });
  return { engagements, torqueInterruptions };
}

const nativeAuto = await Promise.all(rates.map(rate => runScenario(atRate(automatic, rate))));
const timeline = [];
let lastCommand;
const reference = nativeAuto[0];
// Freeze the 60 Hz controller's exact output. These command boundaries
// are representable at every rate, including 480 Hz. This removes feedback
// rescheduling while keeping the gear changes and clutch interruption.
for (let tick = 0; tick < reference.trace.length; tick++) {
  const { inputs } = reference.trace[tick];
  const previous = reference.trace[tick - 1]?.vehicles[0];
  const input = { ...inputs.car, gear: previous?.gear ?? 0, driveScale: previous?.driveScale ?? 1 };
  const encoded = JSON.stringify(input);
  if (encoded !== lastCommand) timeline.push({ tick, actorId: 'car', type: 'input', input });
  lastCommand = encoded;
}
const frozenCommands = { ...controllerOff, id: 'frozen-60hz-commands', tickHz: 60, durationTicks: reference.trace.length, timeline };
const frozen = await Promise.all(rates.map(rate => runScenario(atRate(frozenCommands, rate))));
const exactControl = residuals(reference, frozen[0]);
assert(Object.values(exactControl).every(({ max }) => max === 0), 'Frozen playback must reproduce the originating 60 Hz physics.');

const result = { frequencyHz: rates, durationS: 9, sampleRateHz: 60, runtime: reference.manifest.runtime,
  engineVersion: reference.manifest.engineVersion, rapierVersion: reference.manifest.rapierVersion,
  platform: reference.manifest.platform, modes: {} };
for (const [name, runs] of [
  ['automatic', nativeAuto],
  ['controllerOffInstantaneousRatedSelection', await Promise.all(rates.map(rate => runScenario(atRate(controllerOff, rate))))],
  ['fixedGear2', await Promise.all(rates.map(rate => runScenario(atRate(fixedGear, rate))))],
  ['frozen60HzController', frozen],
  ['frozen60HzGearOnly', await Promise.all(rates.map(rate => runScenario(atRate({ ...frozenCommands, id: 'frozen-60hz-gear-only',
    timeline: frozenCommands.timeline.map(event => ({ ...event, input: { ...event.input, driveScale: 1 } })),
  }, rate))))],
]) {
  result.modes[name] = {
    runs: runs.map(run => ({ hz: run.manifest.tickHz, ticks: run.manifest.durationTicks, checksum: run.checksum,
      final: physical(run.trace.at(-1)), ...(name === 'automatic' ? shiftMetrics(run) : {}) })),
    adjacent: runs.slice(0, -1).map((run, i) => ({ rates: [rates[i], rates[i + 1]], residuals: residuals(run, runs[i + 1]) })),
    versus480Hz: runs.slice(0, -1).map((run, i) => ({ rate: rates[i], residuals: residuals(run, runs.at(-1)) })),
  };
}
result.sameRateControllerEffect = nativeAuto.map((run, i) => ({ rate: rates[i], residuals: residuals(run, frozen[i]) }));
console.log(JSON.stringify(result, null, 2));
