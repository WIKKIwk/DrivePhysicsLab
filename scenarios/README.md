# Reproducible experiments

From the repository root, use Node.js 22 or later.

```sh
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --out run
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --out streamed-run --stream-telemetry
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --compare run/trace.json
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --compare run/trace.json --numeric
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --convergence
```

The original six JSON examples cover straight-line acceleration, braking, steady cornering, suspension bump response, separate input for two cars and resetting one car while another keeps driving. The [scenario schema](../schemas/scenario-v1.schema.json) describes the file format. Runtime validation also checks geometry, known actor IDs, sorted timeline, duplicate events, tick range and non-degenerate road triangles before simulation. `actors` lists vehicles in spawn order. Omit `geometry` for the reference car or provide normalized [VehicleGeometry](../docs/vehicle-geometry.md). Scenario actors use automatic shift unless `automaticShift` is `false`.

## Time and input

Tick zero is the spawn state. A timeline event at tick `N` executes before the `N → N+1` integration interval. An input entry replaces the actor's complete control state and is held until the next input entry. Omitted controls are neutral. A `reset` clears the actor's motion and drivetrain state at the boundary. It retains the current input unless an input entry changes it. `spawn` on a reset is optional. The trace and telemetry contain post-step samples, starting at tick one. Warm-up is expressed as neutral ticks in the scenario.

## Artifacts and comparison

`--out` creates a new directory. `manifest.json` records the scenario hash, trace checksum, engine and Rapier versions, runtime and platform, geometry and tuning hashes per actor, tick rate, duration and configured solver settings. `trace.json` contains the applied inputs, reset commands, vehicle state and contact-force events. `telemetry.json`, `vehicles.csv` and `wheels.csv` use the same post-step rows and column names. Units are in the telemetry JSON and manifest. JSON `null` values, such as slip angle with insufficient contact speed, are empty CSV cells.

For longer recordings, add `--stream-telemetry` to `--out`. It writes the same JSON and CSV files incrementally, waiting for each write before the next simulation tick. The wheel JSON rows are temporarily spooled to disk so that the final file keeps the vehicle array first. Allow extra temporary disk space; if a write fails, the command exits with an error and the output directory may be incomplete. On POSIX, `SIGINT` (Ctrl+C) or `SIGTERM` stops an in-progress recording, removes the temporary wheel spool, and exits with an error; partial files may remain under the requested output directory. This mode does not change simulation results, and it still retains the full trace for the checksum and comparison. It does not apply to `--convergence`.

A local comparison on Linux x86-64 (Node 24.24.0) used the two-vehicle fixture's terrain and 120 Hz tick rate, eight actors 10 m apart across X, throttle at tick 120, brakes at 480 and 4,500 ticks (36,000 actor-ticks). Over three fresh processes per mode, median peak RSS went from 1,011 MiB (collecting, range 996–1,066 MiB) to 686 MiB (streaming, range 682–697 MiB), about 32% lower. Median elapsed time went from 4.63 s to 5.38 s. All five output files were byte-identical between modes. These are example measurements, not memory limits.

Replay compares exactly in the pinned runtime used to record the checksum. `--numeric` permits per-metric differences in continuous state while keeping commands, actor IDs, gear changes and contact counts exact. A mismatch reports the first post-step tick, field path, values and numeric delta where applicable. The [experiment ESM entry](../experiments.mjs) exposes `runScenario`, `firstDivergentTick`, `telemetryCsv` and `timestepConvergence`.

The convergence command rescales timeline ticks to 60, 120 and 240 Hz, with equal physical duration and commands at equal times. A command that falls between ticks on any grid is rejected before a run. The report gives maximum position, speed and wheel-load differences at shared times for 60→120 and 120→240 Hz. Treat these as timestep sensitivity measurements. Contact and shift transitions can move by a discrete tick, and a smaller timestep can increase a particular maximum difference. These fixtures are numerical regressions and provide no empirical vehicle validation.

## Execution limits

The runner accepts 1–32 actors, up to 1,000 Hz, 256 terrain entries and 10,000 timeline events. Scenario and actor IDs are 1–80 characters. A run is limited to 40,000 actor-ticks, calculated as duration in ticks multiplied by the number of actors. Each rate in a convergence run must meet the same limits. All terrain meshes together are limited to 180,000 coordinate values (60,000 XYZ points) and 180,000 indices. A vehicle can describe up to 16 chassis hulls, 256 XYZ points per hull and 361 arch samples per wheel.

The CLI reads regular files up to 2 MiB for a scenario or 128 MiB for a reference trace. The runner retains traces in memory, plus telemetry rows when using the collecting API or the default CLI output mode. For a service that accepts files from outside the application, enforce independent process time and memory budgets.

### Repeatable eight-actor workload

This reconstruction makes the workload explicit; it is not the original input
file. From the repository root:

```sh
work=$(mktemp -d)
node --input-type=module - "$work/scenario.json" <<'JS'
import { readFileSync, writeFileSync } from 'node:fs';
const scenario = JSON.parse(readFileSync('scenarios/two-vehicle-independent-control.json', 'utf8'));
Object.assign(scenario, { id: 'eight-actor-telemetry-benchmark', durationTicks: 4500, timeline: [] });
scenario.actors = Array.from({ length: 8 }, (_, i) => ({
  id: `actor-${i + 1}`, spawn: { x: 10 * i - 35 },
}));
for (const [tick, input] of [[120, { gas: true }], [480, { brake: true }]]) {
  for (const actor of scenario.actors) {
    scenario.timeline.push({ tick, actorId: actor.id, type: 'input', input });
  }
}
writeFileSync(process.argv[2], JSON.stringify(scenario) + '\n');
JS
```

On Linux with GNU `time`, run each mode in a fresh process and compare the
median of three runs. On macOS, use `/usr/bin/time -l` and note the different
units for maximum resident set size.

```sh
for i in 1 2 3; do
  TMPDIR="$work" /usr/bin/time -f '%e s / %M KiB' \
    node scripts/run-scenario.mjs "$work/scenario.json" --out "$work/collect-$i" >/dev/null || exit 1
  TMPDIR="$work" /usr/bin/time -f '%e s / %M KiB' \
    node scripts/run-scenario.mjs "$work/scenario.json" --out "$work/stream-$i" --stream-telemetry >/dev/null || exit 1
  diff -qr "$work/collect-$i" "$work/stream-$i" || exit 1
done
```

On Linux x86-64 with Node 24.24.0, the reconstructed workload took a median
5.228 s and 971.57 MiB peak RSS in collecting mode, versus 5.797 s and
693.87 MiB in streaming mode, measured with per-process resource usage.
All five output files matched across all six runs.
