# DrivePhysicsLab

An open-source vehicle dynamics SDK for JavaScript and Three.js, with an interactive browser laboratory. Use it to prototype four-wheel vehicle handling in games, import your own GLB, or run repeatable vehicle dynamics experiments in Node.js. The physics core runs without a renderer.

**[Drive the Mercedes-Benz 300 SL Gullwing in the live demo](https://wikkiwk.github.io/DrivePhysicsLab/)**

![DrivePhysicsLab running in Chromium with the Mercedes-Benz 300 SL Gullwing, vehicle telemetry, and physics settings](docs/media/playground.jpg)

Use **W/S** to accelerate or brake and reverse, **A/D** to steer, **Space** for the handbrake, **R** to reset, **P** to pause, and **C** to change cameras. The lab includes straight-line, slalom, rough-road, ramp and side-slope stations. Skeleton mode shows tire forces, wheel loads and airflow. To run this checkout locally, serve its root with `python3 -m http.server 8769 --bind 127.0.0.1` and open [localhost:8769](http://127.0.0.1:8769/). The browser needs WebGL 2.

## SDK quick start

Build a local release-candidate tarball from the checkout. In your application, install that file using its absolute path. Use Node.js 22 or later.

```sh
mkdir -p artifacts
npm pack --pack-destination artifacts
# In your application:
npm install /absolute/path/to/DrivePhysicsLab/artifacts/drive-physics-lab-0.2.0-rc.1.tgz
```

### Headless Node.js

```js
import { createSimulationWorld, RAPIER } from 'drive-physics-lab/core';

const road = RAPIER.ColliderDesc.cuboid(25, 0.2, 250).setTranslation(0, -0.2, 0);
const world = await createSimulationWorld({ terrain: [{ collider: road }] });
try {
  world.spawnVehicle('blue', { automaticShift: true });
  for (let tick = 0; tick < 240; tick++) world.step({ blue: { gas: tick >= 60 } });
  console.log(world.time, world.getVehicleSnapshot('blue').speed); // s, m/s
} finally {
  world.dispose();
}
```

See the [Node telemetry example](examples/sdk-headless.mjs) for CSV output.

### Three.js, multiple vehicles, and custom GLB

Install `three` in the application and use a bundler or import map. TypeScript applications using the renderer also need `@types/three`. Load a separate GLB scene for each visual rig. Adapt wheel names to your model and supply them in front-left, front-right, rear-left, rear-right order. Model axes are +Y up, −Z forward, with dimensions in metres.

```js
import { addCars } from './sdk-three.mjs'; // Copy examples/sdk-three.mjs into your app.

const cars = await addCars(scene, '/models/my-car.glb', ['FL', 'FR', 'RL', 'RR']);
// Run inside your application's fixed-timestep loop at cars.world.tickSeconds.
const frame = cars.advance({ blue: { gas: true }, red: { turn: -0.25 } });
// Render with your application's Three.js renderer.
```

[The full integration function](examples/sdk-three.mjs) uses your Three.js instance and its `GLTFLoader`. It calls `prepareMappedVehicle` to measure and rig the wheels, passes the resulting geometry to the core, and applies each actor snapshot with `syncVehicleModel`. Call `cars.dispose()` at teardown and release the Three.js GPU resources your application owns. The [two-vehicle browser example](examples/two-vehicles.html) runs from the local server. The [migration guide](docs/migration.md) covers the legacy single-vehicle API.

## Physics and architecture

- Rapier integrates rigid-body motion and chassis contacts. DrivePhysicsLab computes raycast suspension, spring and damper forces, anti-roll, and tire forces with combined-slip limits.
- The vehicle model includes steering geometry, geared engine and drivetrain control, braking, traction control, and front/rear aerodynamic lift and drag. The lab can overlay a two-dimensional airflow approximation.
- A managed world defaults to 120 Hz, owns the physics clock, and publishes immutable post-tick snapshots. Actors take independent inputs and spawn, reset, or leave at tick boundaries. Terrain is fixed.

```mermaid
flowchart LR
    Scenarios["Scenario JSON and tick timeline"] --> Runner["Headless experiment runner"]
    Runner --> Core["Core: SimulationWorld + vehicle dynamics"]
    Core --> Rapier["Rapier WASM"]
    Core --> Snapshots["Actor snapshots"]
    Snapshots --> Runner
    Runner --> Records["Trace, CSV/JSON telemetry, manifest"]
    Snapshots --> Adapter["Three.js adapter"]
    GLB["GLB and selected wheel nodes"] --> Adapter
    Adapter --> Geometry["VehicleGeometry"]
    Geometry --> Core
    Adapter --> Game["Three.js application"]
    Lab["Browser lab · legacy integration"] --> Core
```

## Reproducible experiments

```sh
npm run scenario -- scenarios/straight-line-acceleration.json --out acceleration-run
npm run scenario -- scenarios/straight-line-acceleration.json --compare acceleration-run/trace.json --numeric
npm run scenario -- scenarios/fixed-gear-acceleration.json --convergence
```

A run records the scenario and configuration hashes, runtime, solver settings, and tick rate. The runner compares checksums in a pinned environment and supports tolerance-based comparison across environments. Numeric parity checks are scoped to the tested configurations. See the [fixtures and scenario format](scenarios/README.md).

## Scientific verification and limitations

The [validation report](VALIDATION.md) records analytical checks for axle loads, braking, cornering, suspension response, aero forces, and selected tire behavior. It also records sensitivity to sampled gear transitions and torque interruption, and a positive full-heave energy residual that decreases with shorter timesteps. The project has no independent empirical validation against measured vehicle data. Use it for game development and engineering education. The demo presets and simulated stopping distances do not establish real-vehicle accuracy or suitability for safety or certification decisions.

## Documentation and contributing

| Documentation | What it covers |
| --- | --- |
| [Public API](docs/api.md), [geometry contract](docs/vehicle-geometry.md) | Entry points, units, inputs, tuning, snapshots and GLB geometry |
| [Architecture](ARCHITECTURE.md), [migration](docs/migration.md) | World ownership, render integration and upgrade paths |
| [Validation](VALIDATION.md), [changelog](CHANGELOG.md) | Numerical and analytical checks, limitations and changes |
| [Roadmap](ROADMAP.md), [contribution opportunities](docs/CONTRIBUTION_OPPORTUNITIES.md) | Planned work and reproducible contribution briefs |

Run `npm ci` and `npm test` to get started. See the [contribution guide](CONTRIBUTING.md) for Chromium, stress, and packed-SDK checks, the [code of conduct](CODE_OF_CONDUCT.md) for participation, and the [security policy](SECURITY.md) for private reports.

## License and attribution

DrivePhysicsLab source is [MIT-licensed](LICENSE). The adapted Mercedes GLB shown in the live demo and screenshot is based on [the Mercedes-Benz 300 SL Gullwing model by vecarz (@heynic)](https://sketchfab.com/3d-models/mercedes-benz-300sl-gullwing-wwwvecarzcom-65edd5814c9842bb9c769388d13fa27f) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). See the [demo asset credits](CREDITS.md) and [SDK dependency notices](THIRD_PARTY_NOTICES.md).
