import assert from 'node:assert/strict';
import { execFileSync, spawn, spawnSync } from 'node:child_process';
import { mkdtemp, readFile, readdir, rm, stat, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import { RAPIER } from '../core.mjs';
import { runScenario } from '../experiments.mjs';
import { runScenarioWithTelemetrySink } from '../src/experiments/runner.mjs';

const fixture = fileURLToPath(new URL('../scenarios/two-vehicle-independent-control.json', import.meta.url));
const cli = fileURLToPath(new URL('../scripts/run-scenario.mjs', import.meta.url));
const source = JSON.parse(await readFile(fixture, 'utf8'));

test('streamed CLI artifacts are byte-identical to collected output', async () => {
  const root = await mkdtemp(join(tmpdir(), 'drivephysicslab-stream-test-'));
  const run = (...args) => execFileSync(process.execPath, [cli, fixture, ...args], {
    encoding: 'utf8', env: { ...process.env, TMPDIR: root, TEMP: root, TMP: root },
  });
  try {
    const collected = join(root, 'collected'), streamed = join(root, 'streamed');
    const original = JSON.parse(run('--out', collected));
    const streamedReport = JSON.parse(run('--out', streamed, '--stream-telemetry', '--compare', join(collected, 'trace.json')));
    const { firstDivergentTick, ...streamedManifest } = streamedReport;
    assert.equal(firstDivergentTick, null);
    assert.deepEqual(streamedManifest, original);
    const outputs = ['manifest.json', 'telemetry.json', 'trace.json', 'vehicles.csv', 'wheels.csv'];
    assert.deepEqual((await readdir(streamed)).sort(), outputs);
    for (const file of outputs) assert.deepEqual(await readFile(join(streamed, file)), await readFile(join(collected, file)), file);
    assert.deepEqual((await readdir(root)).sort(), ['collected', 'streamed']);
  } finally {
    await rm(root, { recursive: true, force: true });
  }
});

for (const signal of ['SIGINT', 'SIGTERM']) {
  test(`streaming removes its wheel spool after ${signal}`, { skip: process.platform === 'win32' }, async () => {
    const root = await mkdtemp(join(tmpdir(), 'drivephysicslab-stream-signal-'));
    let child, finished;
    try {
      const scenario = join(root, 'long.json');
      const output = join(root, 'output');
      await writeFile(scenario, JSON.stringify({ ...source, durationTicks: 6000 }));
      child = spawn(process.execPath, [cli, scenario, '--out', output, '--stream-telemetry'], {
        env: { ...process.env, TMPDIR: root, TEMP: root, TMP: root },
        stdio: ['ignore', 'ignore', 'pipe'],
      });
      let stderr = '';
      child.stderr.setEncoding('utf8').on('data', chunk => { stderr += chunk; });
      finished = new Promise(resolve => {
        child.once('error', error => resolve({ error }));
        child.once('close', (code, terminationSignal) => resolve({ code, terminationSignal }));
      });

      // Wait for a real row, not just the directory or the open file.
      const startDeadline = Date.now() + 15_000;
      let spool;
      while (Date.now() < startDeadline && child.exitCode === null && child.signalCode === null) {
        const name = (await readdir(root)).find(entry => entry.startsWith('drivephysicslab-telemetry-'));
        if (name) {
          const wheelFile = join(root, name, 'wheels.json');
          const info = await stat(wheelFile).catch(error => {
            if (error.code !== 'ENOENT') throw error;
          });
          if (info?.size > 0) {
            spool = name;
            break;
          }
        }
        await delay(10);
      }
      assert.ok(spool, `child did not write wheel rows: ${stderr}`);
      assert.equal(child.kill(signal), true);
      const deadline = new AbortController();
      let exit;
      try {
        exit = await Promise.race([finished, delay(10_000, null, { signal: deadline.signal })]);
      } finally {
        deadline.abort();
      }
      assert.deepEqual(exit, { code: 1, terminationSignal: null }, stderr);
      assert.match(stderr, new RegExp(`interrupted by ${signal}`));
      assert.deepEqual((await readdir(root)).sort(), ['long.json', 'output']);
    } finally {
      if (child?.exitCode === null && child.signalCode === null) child.kill('SIGKILL');
      await finished;
      await rm(root, { recursive: true, force: true });
    }
  });
}

test('streaming requires an output directory and does not apply to convergence', () => {
  for (const args of [['--stream-telemetry'], ['--out', 'unused', '--stream-telemetry', '--convergence']]) {
    const result = spawnSync(process.execPath, [cli, fixture, ...args], { encoding: 'utf8' });
    assert.equal(result.status, 1);
    assert.match(result.stderr, /Usage:/);
  }
});

test('an invalid scenario never creates a streaming output directory', async () => {
  const root = await mkdtemp(join(tmpdir(), 'drivephysicslab-stream-invalid-'));
  try {
    const invalid = join(root, 'invalid.json');
    await writeFile(invalid, JSON.stringify({ ...source, schemaVersion: 2 }));
    const result = spawnSync(process.execPath, [cli, invalid, '--out', join(root, 'output'), '--stream-telemetry'], { encoding: 'utf8' });
    assert.equal(result.status, 1);
    assert.match(result.stderr, /Unsupported scenario version/);
    assert.deepEqual(await readdir(root), ['invalid.json']);
  } finally {
    await rm(root, { recursive: true, force: true });
  }
});

test('telemetry sink backpressures the world and preserves exact row order and values', async () => {
  const collected = await runScenario(source, { recordTelemetry: true });
  const vehicles = [], wheels = [];
  const originalStep = RAPIER.World.prototype.step;
  let steps = 0;
  RAPIER.World.prototype.step = function (...args) { steps++; return originalStep.apply(this, args); };
  let enter, release;
  const entered = new Promise(resolve => { enter = resolve; });
  const gate = new Promise(resolve => { release = resolve; });
  let run;
  try {
    let batches = 0, previousSteps = 0, stepsAtFirstWrite;
    run = runScenarioWithTelemetrySink(source, async sample => {
      if (++batches === 1) {
        stepsAtFirstWrite = steps;
        enter();
        await gate;
      }
      assert(steps > previousSteps);
      previousSteps = steps;
      assert.equal(sample.vehicles[0].tick, batches);
      assert.equal(sample.schemaVersion, 1);
      assert.deepEqual(sample.units, collected.telemetry.units);
      vehicles.push(...sample.vehicles);
      wheels.push(...sample.wheels);
    });
    await Promise.race([entered, run.then(() => { throw new Error('Telemetry sink was never called.'); })]);
    await new Promise(resolve => setImmediate(resolve));
    assert(stepsAtFirstWrite > 0);
    assert.equal(steps, stepsAtFirstWrite);
    release();
    const streamed = await run;
    assert.equal(batches, source.durationTicks);
    assert.equal(streamed.telemetry, null);
    assert.equal(streamed.checksum, collected.checksum);
    assert.deepEqual(streamed.manifest, collected.manifest);
    assert.deepEqual(streamed.trace, collected.trace);
    assert.deepEqual(vehicles, collected.telemetry.vehicles);
    assert.deepEqual(wheels, collected.telemetry.wheels);
  } finally {
    release();
    await run?.catch(() => {});
    RAPIER.World.prototype.step = originalStep;
  }
});

test('a rejected sink write propagates and frees the physics world', async () => {
  const originalFree = RAPIER.World.prototype.free;
  let frees = 0, writes = 0;
  RAPIER.World.prototype.free = function (...args) { frees++; return originalFree.apply(this, args); };
  const failure = new Error('test sink could not write');
  try {
    await assert.rejects(runScenarioWithTelemetrySink(source, async () => {
      if (++writes === 2) throw failure;
    }), error => error === failure);
    assert.equal(writes, 2);
    assert.equal(frees, 1);
  } finally {
    RAPIER.World.prototype.free = originalFree;
  }
});
