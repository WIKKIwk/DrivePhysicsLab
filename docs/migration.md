# Migrating from the playground or legacy entry

The root continues to export `CAR`, `RAPIER`, `PhysicsVehicle`, `createWorld()`, `SimulationWorld`, the renderer helpers and `LAB_VEHICLE_MODELS`. Repository users can still load the Pages demo and local files as before. The SDK tarball contains the legacy profile metadata. Its `asset` path is relative to the repository layout, and applications supply their own GLB URL or binary when using the installed SDK.

For headless JavaScript or TypeScript, import from `drive-physics-lab/core` and `drive-physics-lab/experiments`. Both run without the Three.js peer. For a Three.js application, install the matching peer and import `prepareMappedVehicle` and `syncVehicleModel` from `drive-physics-lab/three`. Load the asset with the application GLTFLoader. A bundler resolves the peer normally. A native browser import map must map `three`, `three/addons/` as needed, and the SDK entries to the installed ESM URLs. The adapter's newly created groups use the application's `three` instance.

Typed renderer imports, including the legacy root renderer declarations, use the `@types/three` peer. The headless subpaths keep both runtime and declaration loading independent of that peer.

For shared worlds, replace per-car `PhysicsVehicle.step(dt, input)` calls with a single `SimulationWorld.step({ id: input })`. Call that once per 120 Hz physics interval, apply poses from `frame.vehicles`, and render at the application's own frame rate. `resetVehicle` acts on one ID and suspension settles on the normal clock. The legacy raw world still supports the earlier per-vehicle step semantics for single-car integrations.

The core targets fixed terrain and four-wheel vehicle dynamics. Absolute production-vehicle accuracy, moving roads and cross-platform bitwise replay fall outside the verified scope. See [VALIDATION.md](../VALIDATION.md) for model limits and measured numerical residuals.

## Input and disposal changes in 0.2.0-rc.1

Managed worlds reject malformed control objects, unknown control keys, non-finite spawn coordinates, and unsupported tuning settings before advancing or allocating an actor. Correct the input or omit an optional field to use its documented default. Legacy `PhysicsVehicle.step` accepts finite positive frame durations up to five seconds. Use fixed-size steps when driving the world from an application clock. Managed and legacy disposal can be called repeatedly. Dispose legacy vehicles before freeing the world they use.

Large experiment files may need partitioning. See the [scenario limits](../scenarios/README.md#execution-limits). Partitioned files are independent experiments unless you supply a separately defined handoff protocol.
