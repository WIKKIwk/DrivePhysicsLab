# DrivePhysicsLab SDK architecture

| Entry point | Responsibilities | Runtime libraries |
| --- | --- | --- |
| `drive-physics-lab/core` | Resolved geometry, tire and suspension models, drivetrain, Rapier and managed world ownership | Embedded Rapier JavaScript and WASM |
| `drive-physics-lab/three` | Mesh measurement and wheel arches, rig fitting, pose updates and legacy `PhysicsVehicle` interpolation | The application's `three` instance |
| `drive-physics-lab/experiments` | Scenario validation, timeline, telemetry, checksum, parity and timestep comparison | Core and Web Crypto |
| `drive-physics-lab` | Legacy core and renderer exports, built-in profile metadata | Core plus bundled legacy Three.js |

The package ships JavaScript ESM and parallel `.d.mts` files. It uses the same code as the playground. The renderer adapters pass a Three.js module to shared rig and interpolation implementations. The dedicated `/three` module imports the consumer peer, and the legacy root uses the checked-in vendor instance. The static Pages demo continues using its own vendor import map and separately shipped UI and model.

## Lifecycle

`initPhysics()` shares one initialization promise per loaded Rapier module. The compatibility bundle embeds WASM and initializes it locally in Node and browsers. Core construction avoids DOM globals and renderer state. An experiment uses `crypto.subtle` in Node 22+ or a secure browser context.

`createSimulationWorld()` initializes Rapier, registers fixed terrain and primes native queries before logical tick zero. A step reads a stable actor list and input set, prepares normal forces, applies them, prepares/apply longitudinal and lateral impulses, calls Rapier `World.step` once, dispatches thresholded contacts and emits immutable post-step state. Add, reset and remove actors at tick boundaries. One actor reset preserves the other actors and world time. The chassis settles as subsequent ticks run. Actor IDs are stable for each lifetime and determine input routing. The renderer receives values in snapshots and applies them to its own game objects.

## Data boundaries

- **Geometry** is serializable chassis-local SI data. The adapter resolves hardpoints, dimensions, projected areas, and an arch lookup table. Create a versioned object with `createVehicleGeometry`.
- **Tuning** is separate configuration for mass, suspension, tires, steering, aero and engine. Preserve field units from the API reference.
- **Input** is a complete per-actor request for a physics interval. A scenario turns sparse timeline commands into held control snapshots.
- **Telemetry** records post-step values and units. It observes the completed world state. Scenario checksums cover simulation trace independently of recording and disk export.

Scientific interpretation, supported model scope and open numerical findings are in [VALIDATION.md](VALIDATION.md). See the [API reference](docs/api.md) and [migration guide](docs/migration.md) for integration details.
