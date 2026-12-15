# Reproducible experiments

From the repository root, use Node.js 22 or later.

```sh
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --out run
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --compare run/trace.json
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --compare run/trace.json --numeric
node scripts/run-scenario.mjs scenarios/straight-line-acceleration.json --convergence
```

The original six JSON examples cover straight-line acceleration, braking, steady cornering, suspension bump response, separate input for two cars and resetting one car while another keeps driving. The [scenario schema](../schemas/scenario-v1.schema.json) describes the file format. Runtime validation also checks geometry, known actor IDs, sorted timeline, duplicate events, tick range and non-degenerate road triangles before simulation. `actors` lists vehicles in spawn order. Omit `geometry` for the reference car or provide normalized [VehicleGeometry](../docs/vehicle-geometry.md). Scenario actors use automatic shift unless `automaticShift` is `false`.

## Time and input

Tick zero is the spawn state. A timeline event at tick `N` executes before the `N → N+1` integration interval. An input entry replaces the actor's complete control state and is held until the next input entry. Omitted controls are neutral. A `reset` clears the actor's motion and drivetrain state at the boundary. It retains the current input unless an input entry changes it. `spawn` on a reset is optional. The trace and telemetry contain post-step samples, starting at tick one. Warm-up is expressed as neutral ticks in the scenario.

## Artifacts and comparison

`--out` creates a new directory. `manifest.json` records the scenario hash, trace checksum, engine and Rapier versions, runtime and platform, geometry and tuning hashes per actor, tick rate, duration and configured solver settings. `trace.json` contains the applied inputs, reset commands, vehicle state and contact-force events. `telemetry.json`, `vehicles.csv` and `wheels.csv` use the same post-step rows and column names. Units are in the telemetry JSON and manifest. JSON `null` values, such as slip angle with insufficient contact speed, are empty CSV cells.

Replay compares exactly in the pinned runtime used to record the checksum. `--numeric` permits per-metric differences in continuous state while keeping commands, actor IDs, gear changes and contact counts exact. A mismatch reports the first post-step tick, field path, values and numeric delta where applicable. The [experiment ESM entry](../experiments.mjs) exposes `runScenario`, `firstDivergentTick`, `telemetryCsv` and `timestepConvergence`.

The convergence command rescales timeline ticks to 60, 120 and 240 Hz, with equal physical duration and commands at equal times. A command that falls between ticks on any grid is rejected before a run. The report gives maximum position, speed and wheel-load differences at shared times for 60→120 and 120→240 Hz. Treat these as timestep sensitivity measurements. Contact and shift transitions can move by a discrete tick, and a smaller timestep can increase a particular maximum difference. These fixtures are numerical regressions and provide no empirical vehicle validation.

## Missing wheel slip angle is not zero

In `straight-line-acceleration.json`, the front-left wheel (`FL`) of `car`
is in contact at tick 1, but the contact speed is too low to calculate a
slip angle. A wheel without contact can also have no slip-angle sample.
The unit of `slipAngleRad` is radians.

Here are the same four fields selected from that wheel row in
`telemetry.json` and `wheels.csv`:

```json
{"tick":1,"actorId":"car","wheelId":"FL","slipAngleRad":null}
```

```csv
tick,actorId,wheelId,slipAngleRad
1,car,FL,
```

The comma after `FL` introduces an empty cell. A measured zero would be
`"slipAngleRad": 0` in JSON and a literal `0` in that CSV cell.

## Execution limits

The runner accepts 1–32 actors, up to 1,000 Hz, 256 terrain entries and 10,000 timeline events. Scenario and actor IDs are 1–80 characters. A run is limited to 40,000 actor-ticks, calculated as duration in ticks multiplied by the number of actors. Each rate in a convergence run must meet the same limits. All terrain meshes together are limited to 180,000 coordinate values (60,000 XYZ points) and 180,000 indices. A vehicle can describe up to 16 chassis hulls, 256 XYZ points per hull and 361 arch samples per wheel.

The CLI reads regular files up to 2 MiB for a scenario or 128 MiB for a reference trace. The runner retains traces in memory, with additional rows when recording is enabled. For a service that accepts files from outside the application, enforce independent process time and memory budgets.
