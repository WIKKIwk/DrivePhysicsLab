import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { once } from 'node:events';
import { cp, mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { tmpdir } from 'node:os';
import { extname, join, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { assertMatchesScenarioSchema, compileScenarioSchema, withExplicitGeometry } from './scenario-schema.mjs';

const root = fileURLToPath(new URL('../', import.meta.url));
const npmCli = process.env.npm_execpath;
if (!npmCli) throw new Error('Run through npm run test:sdk.');
const npm = (cwd, ...args) => execFileSync(process.execPath, [npmCli, ...args], { cwd, encoding: 'utf8' });
const work = await mkdtemp(join(tmpdir(), 'drivephysicslab-sdk-'));
const fixture = new URL('./fixtures/sdk/', import.meta.url);
const tscArgs = ['--strict', '--module', 'NodeNext', '--target', 'ES2022', '--lib', 'ES2022,DOM,DOM.Iterable', '--outDir', 'dist'];

async function prepareConsumer(name, tarball, files, dependencies) {
  const cwd = join(work, name);
  await mkdir(cwd);
  await writeFile(join(cwd, 'package.json'), JSON.stringify({ name, private: true, type: 'module' }));
  for (const file of files) await cp(new URL(file, fixture), join(cwd, file));
  npm(cwd, 'install', '--ignore-scripts', '--no-audit', '--no-fund', tarball, 'typescript@5.9.3', ...dependencies);
  execFileSync(process.execPath, [join(cwd, 'node_modules/typescript/bin/tsc'), ...tscArgs, files[0]], { cwd, stdio: 'inherit' });
  return cwd;
}

async function browserCheck(directory) {
  const server = createServer(async (request, response) => {
    try {
      const path = new URL(request.url, 'http://local.invalid').pathname;
      const target = resolve(directory, '.' + (path === '/' ? '/index.html' : decodeURIComponent(path)));
      if (!target.startsWith(directory + sep)) throw new Error('Invalid test resource');
      const mime = { '.html': 'text/html', '.mjs': 'text/javascript', '.js': 'text/javascript', '.json': 'application/json' };
      const content = await readFile(target);
      response.writeHead(200, { 'Content-Type': mime[extname(target)] ?? 'application/octet-stream' }).end(content);
    } catch {
      response.writeHead(404).end();
    }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  let browser;
  try {
    browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
    const page = await browser.newPage();
    const failures = [], urls = [];
    page.on('pageerror', error => failures.push(error.message));
    page.on('request', request => urls.push(request.url()));
    await page.goto(`http://127.0.0.1:${server.address().port}/`);
    try {
      await page.waitForFunction(() => document.body.dataset.sdk === 'passed', null, { timeout: 20_000 });
    } catch (error) {
      if (failures.length) throw new Error(failures.join('\n'), { cause: error });
      throw error;
    }
    assert.deepEqual(failures, []);
    assert(urls.some(url => url.endsWith('/vendor/rapier/dist/rapier.mjs')));
    assert(urls.every(url => !url.endsWith('.wasm') && !url.includes('drive-physics-lab/vendor/build')));
    console.log(`Consumer B: Chromium ${browser.version()}, custom GLB, consumer Three.js, WebGL draw and independent controls passed.`);
  } finally {
    await browser?.close();
    await new Promise(resolveClose => server.close(resolveClose));
  }
}

try {
  const supplied = process.argv[2] ? resolve(process.argv[2]) : undefined;
  const [packed] = JSON.parse(npm(root, 'pack', '--json', '--pack-destination', work, ...(supplied ? [supplied] : [])));
  const paths = packed.files.map(file => file.path);
  assert.match(packed.integrity, /^sha512-/);
  for (const expected of ['LICENSE', 'THIRD_PARTY_NOTICES.md', 'vendor/LICENSE', 'vendor/rapier/LICENSE',
    'core.d.mts', 'three.d.mts', 'experiments.d.mts', 'SECURITY.md', 'CHANGELOG.md',
    'schemas/scenario-v1.schema.json', 'schemas/vehicle-geometry-v1.schema.json']) assert(paths.includes(expected), expected);
  assert(paths.every(path => !/^(assets|tests|src\/lab\/ui|docs\/media)\//.test(path) &&
    !path.includes('driving-lab-ui') && !path.endsWith('.mjs.map') && !path.startsWith('node_modules/')));
  for (const excluded of ['index.html', 'src/lab/driving-lab.mjs', 'src/shared/cabin-motion.mjs', 'examples/three.mjs']) {
    assert(!paths.includes(excluded), `Demo file in SDK: ${excluded}`);
  }
  const tarball = supplied ?? join(work, packed.filename);
  const node = await prepareConsumer('clean-headless', tarball, ['headless.mts'], []);
  const installed = join(node, 'node_modules/drive-physics-lab');
  const loadInstalled = async path => JSON.parse(await readFile(join(installed, path), 'utf8'));
  const manifest = await loadInstalled('package.json');
  for (const section of ['dependencies', 'peerDependencies', 'optionalDependencies']) {
    assert.equal(manifest[section]?.ajv, undefined, `Ajv must not be a runtime dependency in ${section}`);
  }
  const validateSchema = compileScenarioSchema(
    await loadInstalled('schemas/scenario-v1.schema.json'),
    await loadInstalled('schemas/vehicle-geometry-v1.schema.json'),
  );
  const geometryFixture = withExplicitGeometry(await loadInstalled('scenarios/straight-line-acceleration.json'));
  assertMatchesScenarioSchema(validateSchema, geometryFixture, 'packed scenario with explicit geometry');
  await writeFile(join(node, 'geometry-scenario.json'), JSON.stringify(geometryFixture));
  execFileSync(process.execPath, ['--input-type=module', '-e', `
    import assert from 'node:assert/strict';
    import { createRequire } from 'node:module';
    import { createWorld, initPhysics } from 'drive-physics-lab';
    import { createSimulationWorld } from 'drive-physics-lab/core';
    import { validateScenario } from 'drive-physics-lab/experiments';
    import geometryFixture from './geometry-scenario.json' with { type: 'json' };
    import scenarioSchema from 'drive-physics-lab/schemas/scenario-v1.schema.json' with { type: 'json' };
    import vehicleSchema from 'drive-physics-lab/schemas/vehicle-geometry-v1.schema.json' with { type: 'json' };
    assert.equal(scenarioSchema.properties.schemaVersion.const, 1);
    assert.equal(vehicleSchema.properties.schemaVersion.const, 1);
    assert.deepEqual(validateScenario(geometryFixture).actors[0].geometry, geometryFixture.actors[0].geometry);
    await assert.rejects(import('ajv'), { code: 'ERR_MODULE_NOT_FOUND' });
    await assert.rejects(import('three'), { code: 'ERR_MODULE_NOT_FOUND' });
    assert.equal(createRequire(import.meta.url)('drive-physics-lab').createWorld, createWorld);
    await initPhysics();
    createWorld().free();
    (await createSimulationWorld()).dispose();
  `], { cwd: node, stdio: 'inherit' });
  execFileSync(process.execPath, ['dist/headless.mjs'], { cwd: node, stdio: 'inherit' });
  const example = execFileSync(process.execPath, ['node_modules/drive-physics-lab/examples/sdk-headless.mjs'], {
    cwd: node, encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'],
  });
  assert.equal(example.trimEnd().split('\n').length, 1081);
  const three = await prepareConsumer('clean-three', tarball, ['browser.mts', 'index.html'], ['three@0.186.1', '@types/three@0.186.0']);
  await browserCheck(three);
  console.log(`SDK tarball: ${packed.size} compressed bytes, ${packed.unpackedSize} unpacked bytes, ${packed.entryCount} files. Both TypeScript consumers passed.`);
} finally {
  await rm(work, { recursive: true, force: true });
}
