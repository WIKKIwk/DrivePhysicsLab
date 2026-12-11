import { constants } from 'node:fs';
import { mkdir, open, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { parseArgs } from 'node:util';
import { TRACE_TOLERANCES, firstDivergentTick, runScenario, telemetryCsv, timestepConvergence } from '../experiments.mjs';

async function readJson(path, limit) {
  const file = await open(path, constants.O_RDONLY | (constants.O_NONBLOCK ?? 0));
  try {
    const status = await file.stat();
    const { size } = status;
    if (!status.isFile() || size > limit) throw new RangeError(`${path} must be a regular file up to ${limit} bytes.`);
    const buffer = Buffer.alloc(size + 1);
    let length = 0;
    while (length < buffer.length) {
      const { bytesRead } = await file.read(buffer, length, buffer.length - length, length);
      if (!bytesRead) break;
      length += bytesRead;
    }
    if (length !== size) throw new Error(`${path} changed size while being read.`);
    return JSON.parse(buffer.toString('utf8', 0, length));
  } finally {
    await file.close();
  }
}

async function main() {
  const { values, positionals } = parseArgs({ allowPositionals: true, options: {
    out: { type: 'string' }, compare: { type: 'string' }, numeric: { type: 'boolean' }, convergence: { type: 'boolean' },
  } });
  if (positionals.length !== 1 || values.convergence && values.compare || values.numeric && !values.compare) {
    throw new Error('Usage: node scripts/run-scenario.mjs <scenario.json> [--out <new-directory>] [--convergence | --compare <trace.json> [--numeric]]');
  }
  const source = await readJson(positionals[0], 2 * 1024 ** 2);
  if (values.convergence) {
    const report = await timestepConvergence(source);
    const text = JSON.stringify(report, null, 2) + '\n';
    if (values.out) {
      await mkdir(values.out);
      await writeFile(join(values.out, 'convergence.json'), text, { flag: 'wx' });
    }
    console.log(text.trimEnd());
    return;
  }

  const reference = values.compare ? await readJson(values.compare, 128 * 1024 ** 2) : null;
  if (values.compare && !Array.isArray(reference)) throw new TypeError('--compare requires a trace array.');
  const result = await runScenario(source, { recordTelemetry: Boolean(values.out) });
  const difference = reference && firstDivergentTick(reference, result.trace, values.numeric ? TRACE_TOLERANCES : {});
  if (values.out) {
    await mkdir(values.out);
    const files = {
      'manifest.json': JSON.stringify(result.manifest, null, 2) + '\n',
      'trace.json': JSON.stringify(result.trace) + '\n',
      'telemetry.json': JSON.stringify(result.telemetry) + '\n',
      'vehicles.csv': telemetryCsv(result.telemetry, 'vehicles'),
      'wheels.csv': telemetryCsv(result.telemetry, 'wheels'),
    };
    for (const [file, contents] of Object.entries(files)) await writeFile(join(values.out, file), contents, { flag: 'wx' });
  }
  console.log(JSON.stringify({ ...result.manifest, ...(reference ? { firstDivergentTick: difference } : {}) }, null, 2));
  if (difference) process.exitCode = 1;
}

main().catch(error => {
  console.error(error.message);
  process.exitCode = 1;
});
