import { readFile } from 'node:fs/promises';
import { runScenario, telemetryCsv } from 'drive-physics-lab/experiments';

const scenario = JSON.parse(await readFile(new URL('../scenarios/straight-line-acceleration.json', import.meta.url), 'utf8'));
const { manifest, telemetry } = await runScenario(scenario, { recordTelemetry: true });
console.error(manifest.checksum);
process.stdout.write(telemetryCsv(telemetry, 'vehicles'));
