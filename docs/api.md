# SDK API reference

Use Node.js 22+ or a browser with ESM and WebAssembly. The Three.js adapter accepts the `three` 0.186.x peer and relies on the consumer for GLB loading and rendering. TypeScript Three.js consumers install `@types/three` 0.186.x in their development environment. The [declarations](../core.d.mts) define the complete managed core surface and the commonly used raw Rapier interop methods. The raw namespace exposes the upstream Rapier runtime.

## Core

| Function or method | Contract |
| --- | --- |
| `initPhysics()` | Returns a shared promise for initializing the embedded Rapier WASM. Await it before using `createWorld()` or `new SimulationWorld()`. The async managed factory initializes automatically. |
| `createVehicleGeometry(source?)` | Resolves and validates [geometry v1](vehicle-geometry.md) from the reference car, a legacy model rig or a serialized v1 geometry. Coordinates are +Y up, −Z forward and +X right. |
| `createSimulationWorld({ tickHz, terrain })` | Default 120 Hz. `terrain` is a list of Rapier collider descriptors with `paved` or `dirt` surface tags. Primes fixed terrain queries at setup. |
| `world.spawnVehicle(id, { spawn, geometry, tuning, automaticShift })` | Stable string ID, initial snapshot, optional world pose. `spawn.y` is road elevation at spawn, and `yaw` is in radians. The default automatic-shift mode is off for the managed world. |
| `world.step({ [actorId]: input })` | Exactly one world tick. Missing input is neutral for this interval. The returned snapshot contains all vehicles, simulated time in seconds and thresholded contact forces in newtons. |
| `world.getVehicleSnapshot(id)` | Last published snapshot for the actor. Wheel arrays are FL, FR, RL, RR. |
| `world.resetVehicle(id, spawn?)` | Clears motion and drivetrain state on the target actor. Uses its original spawn by default. Other actors and the world tick are preserved. |
| `world.removeVehicle(id)` / `world.dispose()` | Remove an actor or release native world resources. |

Input fields are `gas`, `brake`, `handbrake`, `turn` in [−1, 1], optional `gear` in [−1, 6] and optional `driveScale`. Braking against the current direction and acceleration in reverse share the same `brake` button convention in the playground. Gear −1 is reverse, 0 is neutral. With `automaticShift: true`, the controller's new command is used on the next interval unless explicit gear or torque scale is supplied. An actor's snapshot reports `gear` and `driveScale` from the controller or `null` with the controller off. In the rated engine, omitting `gear` with the controller off uses instantaneous gear selection.

`LAB_VEHICLE_DEFAULTS` records the defaults. Mass is kg, center height is m, speed limit is km/h, crank power is PS, torque is N·m, and engine size is litres. `frontWeight` is a fraction. Spring and anti-roll inputs are **N/mm**, damping is N·s/m, `rearPeakSlipDeg` and `windBearing` are degrees, rear grip and differential lock use percentages, and `targetSlip` is a fraction. Aerodynamic coefficients and grip multipliers are dimensionless.

`PhysicsVehicle.step(dt, input)` is the legacy single-vehicle path. That method advances its raw Rapier world. A managed `SimulationWorld` owns stepping for multiple vehicles. Raw controller and chassis operations are available as an interop escape hatch on the legacy path. [Core declarations](../core.d.mts)

## Three.js adapter

`prepareMappedVehicle(scene, wheels, name?)` uses four distinct wheel nodes selected from the consumer's loaded GLB in FL/FR/RL/RR order. `prepareLabVehicle(scene, profile)` resolves a named profile. The returned rig has consumer-owned `Group` objects for the root, pivots and steering wheel. Read its fitted dimensions with `createVehicleGeometry(rig.geometry)`. `syncVehicleModel(rig, snapshot)` applies position, chassis quaternion, suspension travel and wheel rotation. The legacy `VehicleInterpolation` class accepts a `PhysicsVehicle`, cabin pose and time, and can produce a render pose between ticks. [Adapter declarations](../three.d.mts) · [Two-car integration example](../examples/sdk-three.mjs)

## Experiments and telemetry

`validateScenario(value)` checks v1 JSON and cross-references before simulation. `runScenario(value, { recordTelemetry: true })` returns the manifest, trace, checksum and telemetry rows. Vehicle and collision snapshots within the trace are immutable. `firstDivergentTick(before, after, tolerances?)` compares exact values by default. `TRACE_TOLERANCES` changes continuous comparisons to unit-specific thresholds. `telemetryCsv(telemetry, 'vehicles' | 'wheels')` serializes the same data and field order as the JSON rows. `timestepConvergence(scenario)` compares 60/120/240 Hz at shared sample times.

Vehicle rows use metres, m/s, m/s², radians and counts. Wheel rows use metres, rad/s, radians, newtons and a dimensionless slip ratio. A missing slip angle is JSON `null` and an empty CSV field. Join samples by `tick` and `actorId`; add `wheelId` for wheel scope. `units` records every column. [Scenario protocol](../scenarios/README.md) · [Experiment declarations](../experiments.d.mts) · [Headless example](../examples/sdk-headless.mjs)

## Input validation and ownership

Managed actors use partial tuning settings from `VehicleTuning`. Inputs are plain objects and accept **gas**, **brake**, and **handbrake** as booleans, **turn** in [−1, 1], **gear** as an integer from −1 to 6, and **driveScale** in [0, 1.1]. Invalid inputs are rejected before any actor advances. Optional keys may be omitted. Legacy `PhysicsVehicle.step(dt)` accepts a finite duration in (0, 5] seconds.

Call `SimulationWorld.dispose()` after its last use. It releases actor native bodies/controllers, the event queue and Rapier world. For the legacy API, dispose each vehicle before freeing the caller-owned Rapier world. Both vehicle and managed-world disposal are idempotent. The application owns its Three.js scene and GPU resources.
