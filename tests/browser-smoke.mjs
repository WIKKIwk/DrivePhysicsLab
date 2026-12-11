import assert from 'node:assert/strict';
import { once } from 'node:events';
import { readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { extname, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { TRACE_TOLERANCES, firstDivergentTick, runScenario } from '../experiments.mjs';
import { managedGearTrace, managedParityTrace } from './fixtures/managed-parity.mjs';

const root = resolve(fileURLToPath(new URL('..', import.meta.url)));
const base = '/DrivePhysicsLab/';
const mime = {
  '.html': 'text/html', '.css': 'text/css', '.js': 'text/javascript', '.mjs': 'text/javascript',
  '.glb': 'model/gltf-binary', '.woff2': 'font/woff2', '.json': 'application/json',
};
const server = createServer(async (request, response) => {
  try {
    const path = decodeURIComponent(new URL(request.url, 'http://localhost').pathname);
    const file = resolve(root, path.slice(base.length) || 'index.html');
    if (!path.startsWith(base) || !file.startsWith(root + sep)) throw new Error('Outside the demo');
    const body = await readFile(file);
    response.writeHead(200, { 'Content-Type': mime[extname(file)] || 'application/octet-stream' });
    response.end(body);
  } catch {
    response.writeHead(404).end();
  }
});
server.listen(0, '127.0.0.1');
await once(server, 'listening');

let browser;
try {
  browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: { width: 1280, height: 900 } });
  page.setDefaultTimeout(45_000);
  await page.addInitScript(() => {
    const counts = { blobFetches: 0, embeddedDecodes: 0, Buffer: 0, Texture: 0, VertexArray: 0 };
    window.glbLifecycle = () => ({ ...counts });
    const fetch = window.fetch;
    window.fetch = function (resource, ...options) {
      if (String(resource?.url ?? resource).startsWith('blob:')) counts.blobFetches++;
      return fetch.call(this, resource, ...options);
    };
    const createImageBitmap = window.createImageBitmap;
    window.createImageBitmap = function (source, ...options) {
      if (source instanceof Blob) counts.embeddedDecodes++;
      return createImageBitmap.call(this, source, ...options);
    };
    const gl = WebGL2RenderingContext.prototype;
    for (const kind of ['Buffer', 'Texture', 'VertexArray']) {
      const live = new WeakSet();
      const create = gl['create' + kind], remove = gl['delete' + kind];
      gl['create' + kind] = function () {
        const resource = create.call(this);
        if (resource) { live.add(resource); counts[kind]++; }
        return resource;
      };
      gl['delete' + kind] = function (resource) {
        if (live.delete(resource)) counts[kind]--;
        return remove.call(this, resource);
      };
    }
  });
  const graphics = () => page.evaluate(async () => {
    for (let i = 0; i < 3; i++) await new Promise(resolveFrame => requestAnimationFrame(resolveFrame));
    return window.glbLifecycle();
  });
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('response', response => {
    if (response.status() >= 400 && new URL(response.url()).pathname.startsWith(base)) {
      errors.push(`${response.status()} ${response.url()}`);
    }
  });
  const state = () => page.evaluate(() => window.drivePhysicsLab.state);
  const url = `http://127.0.0.1:${server.address().port}${base}`;
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => window.drivePhysicsLab?.state.contacts === 4);
  const initial = await state();
  assert.equal(initial.vehicle, 'mercedes300sl');
  assert.equal(initial.wheels, 4);
  assert.match(await page.locator('#vehicle-name').textContent(), /Mercedes-Benz 300 SL/);

  await page.keyboard.down('w');
  await page.waitForFunction(() => window.drivePhysicsLab.state.speed > 2);
  await page.keyboard.up('w');
  await page.locator('#pause').click();
  const paused = await state();
  assert.equal(paused.paused, true);
  assert(Math.hypot(paused.position.x - initial.position.x, paused.position.z - initial.position.z) > .2);
  await page.evaluate(() => new Promise(resolve => {
    let frames = 4;
    const next = () => --frames === 0 ? resolve() : requestAnimationFrame(next);
    requestAnimationFrame(next);
  }));
  assert.equal((await state()).time, paused.time);
  await page.locator('#respawn').click();
  const reset = await state();
  assert.equal(reset.contacts, 4);
  assert(Math.abs(reset.speed) < .1);
  assert(Math.hypot(reset.position.x - initial.position.x, reset.position.z - initial.position.z) < .1);

  const stockGraphics = await graphics();
  // Import through the same file input and confirmation dialog as a user.
  await page.locator('#car-file').setInputFiles(resolve(root, 'assets/mercedes-300sl.glb'));
  await page.locator('#wheel-dialog').waitFor({ state: 'visible' });
  for (let index = 0; index < 4; index++) assert(await page.locator(`#import-wheel-${index}`).inputValue());
  await page.locator('#drive-import').click();
  await page.locator('#wheel-dialog').waitFor({ state: 'hidden' });
  const imported = await state();
  assert.notEqual(imported.vehicle, initial.vehicle);
  assert.equal(imported.wheels, 4);
  assert.equal(imported.contacts, 4);

  await page.getByText('Road and brake test', { exact: true }).click();
  const workerEvent = page.waitForEvent('worker');
  await page.locator('#brake-trial').click();
  assert.match((await workerEvent).url(), /lab-braking-worker\.mjs$/);
  const results = await page.waitForFunction(() => {
    const text = document.querySelector('#brake-distances').textContent;
    return text.includes('Ice ·') || text.includes('Could not run') ? text : false;
  });
  const output = await results.jsonValue();
  const lines = output.split('\n');
  assert.equal(lines.length, 4, output);
  const names = ['Dry asphalt', 'Wet asphalt', 'Snow', 'Ice'];
  const distances = lines.map((line, index) => {
    const [name, value] = line.split(' · ');
    assert.equal(name, names[index]);
    assert.match(value, /^\d+\.\d m$/);
    return Number.parseFloat(value);
  });
  assert(distances.every((value, index) => value > (distances[index - 1] ?? 0)), output);
  await page.locator('#pause').click();
  await page.waitForFunction(time => !window.drivePhysicsLab.state.paused && window.drivePhysicsLab.state.time > time, paused.time);
  assert.deepEqual(errors, []);
  console.log(`Chromium ${browser.version()}: demo, GLB import, pause, reset, and brake Worker passed (${distances.join(', ')} m).`);

  const selector = page.locator('#vehicle-model');
  const switchVehicle = async id => {
    await selector.selectOption(id);
    await page.waitForFunction(id => window.drivePhysicsLab.state.vehicle === id, id);
    return graphics();
  };
  for (let cycle = 0; cycle < 3; cycle++) {
    const active = await graphics();
    assert(active.embeddedDecodes > stockGraphics.embeddedDecodes);
    assert(active.Buffer > stockGraphics.Buffer, 'The custom GLB should allocate GPU buffers while active.');
    assert.equal(active.blobFetches, stockGraphics.blobFetches, 'Embedded images must bypass blob URL fetch.');
    const disposed = await switchVehicle(initial.vehicle);
    for (const kind of ['Buffer', 'Texture', 'VertexArray']) assert.equal(disposed[kind], stockGraphics[kind], kind);
    if (cycle < 2) {
      const reloaded = await switchVehicle(imported.vehicle);
      assert(reloaded.embeddedDecodes > disposed.embeddedDecodes, 'The saved GLB must be parsed again.');
    }
  }
  console.log('Repeated textured GLB loading released its WebGL resources.');

  const browserTrace = await page.evaluate(async () => {
    const { managedParityTrace } = await import('./tests/fixtures/managed-parity.mjs');
    return managedParityTrace();
  });
  const nodeTrace = await managedParityTrace();
  const tolerances = { positionM: .002, speedMps: .002, yawRad: .0002, wheelLoadN: 3, wheelSlip: .003 };
  const maxDeltas = Object.fromEntries(Object.keys(tolerances).map(metric => [metric, 0]));
  assert.equal(browserTrace.length, nodeTrace.length);
  for (const [index, checkpoint] of browserTrace.entries()) {
    assert.equal(checkpoint.length, nodeTrace[index].length);
    for (const [actor, sample] of checkpoint.entries()) {
      const expected = nodeTrace[index][actor];
      for (const tag of ['id', 'tick', 'contacts']) assert.equal(sample[tag], expected[tag]);
      for (const [metric, tolerance] of Object.entries(tolerances)) {
        const actualValues = [sample[metric]].flat(), expectedValues = [expected[metric]].flat();
        assert.equal(actualValues.length, expectedValues.length);
        for (const [i, value] of actualValues.entries()) {
          const delta = Math.abs(value - expectedValues[i]);
          assert(delta <= tolerance, `${sample.id} tick ${sample.tick} ${metric}: ${delta} > ${tolerance}`);
          maxDeltas[metric] = Math.max(maxDeltas[metric], delta);
        }
      }
    }
  }
  console.log('Node–Chromium managed parity passed. Max absolute deltas:', JSON.stringify(maxDeltas));

  const nodeShifts = await managedGearTrace();
  assert(nodeShifts.some(({ gear }) => gear >= 2));
  assert.deepEqual(await page.evaluate(async () => {
    const { managedGearTrace } = await import('./tests/fixtures/managed-parity.mjs');
    return managedGearTrace();
  }), nodeShifts);
  console.log('Node–Chromium gear events match:', JSON.stringify(nodeShifts));

  const scenarioFile = 'scenarios/two-vehicle-independent-control.json';
  const nodeExperiment = await runScenario(JSON.parse(await readFile(resolve(root, scenarioFile), 'utf8')));
  const browserExperiment = await page.evaluate(async file => {
    const { runScenario } = await import('./experiments.mjs');
    const scenario = await (await fetch('./' + file)).json();
    return runScenario(scenario);
  }, scenarioFile);
  assert.equal(browserExperiment.manifest.scenarioHash, nodeExperiment.manifest.scenarioHash);
  assert.deepEqual(browserExperiment.manifest.actors, nodeExperiment.manifest.actors);
  assert.deepEqual(firstDivergentTick(nodeExperiment.trace, browserExperiment.trace, TRACE_TOLERANCES), null);
  console.log(`Node–Chromium experiment parity passed at all ${nodeExperiment.trace.length} ticks.`);

  await page.goto(url + 'examples/two-vehicles.html', { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => document.querySelector('#status').textContent === 'Ready');
  await page.keyboard.down('w');
  await page.waitForFunction(() => Number.parseInt(document.querySelector('#first-speed').textContent) >= 6);
  await page.keyboard.up('w');
  assert.equal(await page.locator('#second-speed').textContent(), '0 km/h');
  await page.keyboard.press('r');
  await page.waitForFunction(() => document.querySelector('#first-speed').textContent === '0 km/h');
  await page.keyboard.down('ArrowUp');
  await page.waitForFunction(() => Number.parseInt(document.querySelector('#second-speed').textContent) >= 6);
  await page.keyboard.up('ArrowUp');
  assert.equal(await page.locator('#first-speed').textContent(), '0 km/h');
  assert.deepEqual(errors, []);
  console.log('Three.js managed two-vehicle example passed independent controls and reset.');
} finally {
  await browser?.close();
  await new Promise(resolve => server.close(resolve));
}
