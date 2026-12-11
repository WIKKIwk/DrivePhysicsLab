# DrivePhysicsLab 0.2.0-rc.1 release readiness

Local audit on 2026-12-11. The working tree started on `132bdc46a6b5f8909232e07a32f5f74975ff1718` with uncommitted Phase 1–6 work. The review included tracked changes against HEAD and the untracked SDK modules, tests, fixtures, declarations, workflow and documentation. Those phases remain in the working tree. Existing formulas, tuning, legacy reference hashes and the compiled browser UI are preserved.

## Engineering audit

| Area | Finding and disposition |
| --- | --- |
| Core and compatibility | The root retains legacy rendering and physics entry points. Core and experiments load without a Three.js install. The Three adapter uses the installed application's peer. Packed declarations type-check in two clean consumers. |
| Managed input and lifecycle | Validation precedes native actor allocation and per-tick preparation. Failed collider construction releases the partial actor. Legacy vehicle disposal is repeat-safe and the managed world releases the queue, bodies, controllers and world. Spawn/reset/remove leave the other actors' snapshots and clock intact. |
| Scenario inputs | Added actor-tick, mesh, timeline and payload budgets invoked before work or copying oversized data. Comparisons reject malformed arrays, overnested traces and invalid overrides. Limits are described in the [scenario guide](../scenarios/README.md#execution-limits). |
| Compatibility limits | Managed inputs require known controls with supported types and ranges. Oversized scenarios and geometry, and legacy frame durations outside (0, 5] s, now raise errors. These guardrails can affect callers relying on invalid or unbounded input. [Migration guide](migration.md#input-and-disposal-changes-in-020-rc1) |
| Remaining input exposure | Native interop and custom GLB/geometry are intended for trusted application input. Work limits are not a sandbox. A long recording still retains a full trace in memory. Service-level resource isolation and hardware GPU memory behavior remain open. |

### Source and test inventory

Physical lines include blanks and comments. Counted JavaScript ESM, declarations, TS/TSX, HTML and authored CSS. Generated bundles, vendor code, dependency trees, assets, JSON fixtures and Markdown are excluded.

| Scope | Files | Physical LOC | Nonblank LOC |
| --- | ---: | ---: | ---: |
| Source, scripts and examples | 60 | 7,055 | 6,662 |
| Tests and executable fixtures | 16 | 2,788 | 2,633 |

### Local verification

Twelve executable suites passed locally: nine entrypoints via `npm test`, and separate Chromium, stress and packed-SDK runners. There are nine registered `node:test` cases (eight robustness and one stress), 29 analytical checks, five legacy fixtures, seven Phase 6→7 exact scenario comparisons, 20 timestep diagnostic runs, and two installed consumer cases. Older scripts contain grouped checks and data-driven loops, so there is no single registered case total across those scripts. There are 460 source assertion sites across the test files.

| Check | Result |
| --- | --- |
| Node matrix | Node 22.23.1, 24.24.0 and 26.15.0 passed on macOS ARM64. Node 22/Rapier 0.21.0 matched all five pinned legacy hashes exactly. Other Node runtimes passed the existing tolerance comparisons. |
| Multi-actor parity | Managed and legacy yielded 960 identical pose, velocity and tire ticks each for direct input and automatic shifts. Node and Chromium agreed across 600 experiment ticks and shifted at ticks 214 and 595. |
| Chromium 159.0.8154.6 | Four-wheel Mercedes load, imported GLB, pause, reset, braking Worker and shared-world example passed. Simulated Worker distances were 31.3, 39.7, 88.4 and 249.8 m for dry asphalt, wet asphalt, snow and ice. |
| Lifecycle and memory | 12,000 ticks over 100 s after warm-up, with 2,000 temporary actors spanning active ticks. 2,002 native bodies and 2,002 controllers were created and removed. Exactly 12,000 additional Rapier steps and one free each for the world and event queue. Retained JS heap changed by +1,005,544 B after forced GC and WASM linear memory grew by one page (1,245,184→1,310,720 B). RSS changed by +254,918,656 B in this run. A separate idle/churn probe reached 36,000 ticks per pass with stable WASM pages and non-monotonic RSS. Long-lived browser/GPU memory remains uncharacterized. |
| Packed SDK | Consumer A ran without Three.js and exported 1,200 wheel rows with matching replay. Consumer B imported its own GLB and Three.js, rendered the resulting rigs and controlled two vehicles independently. Both passed strict TypeScript checks. The legacy root, Node ESM-and-require compatibility in the tested runtime, and both JSON schema subpath imports were exercised. |
| Configuration | `actionlint` 1.7.12 checked the workflow. `cffconvert` 2.0.0 validated the citation file against CFF 1.2.0. |

### Public entry points

| Path | Surface |
| --- | --- |
| `.` | 21 runtime exports. The 15 core names plus `DEFAULT_VEHICLE`, `LAB_VEHICLE_MODELS`, `prepareLabVehicle`, `prepareMappedVehicle`, `syncVehicleModel`, `VehicleInterpolation`. |
| `./core` | 15 runtime exports. `CAR`, `DrivetrainControl`, `GEOMETRY_VERSION`, `LAB_VEHICLE_DEFAULTS`, `LabVehicleDynamics`, `PHYSICS_TICK_SECONDS`, `PhysicsVehicle`, `RAPIER`, `SOLVER_SETTINGS`, `SimulationWorld`, `WHEEL_ORDER`, `createSimulationWorld`, `createVehicleGeometry`, `createWorld`, `initPhysics`. |
| `./three` | Four runtime exports. `prepareLabVehicle`, `prepareMappedVehicle`, `syncVehicleModel`, `VehicleInterpolation`. |
| `./experiments` | Seven runtime exports. `SCENARIO_VERSION`, `TRACE_TOLERANCES`, `firstDivergentTick`, `runScenario`, `telemetryCsv`, `timestepConvergence`, `validateScenario`. |
| `./schemas/*` | Two included JSON Schema v1 files, for scenarios and vehicle geometry. |

The [API reference](api.md) describes units, defaults, corrected ownership guidance and entry points. The ESM package uses optional peers `three` and `@types/three` with `^0.186.0`, no mandatory registry runtime dependencies and embedded Rapier WASM. See exact archive bytes and integrity in the [package-size report](package-size.md).

### Performance baselines

Phase 6 control came from the previous local tarball plus the common cabin/test harness excluded from that tarball. Node 22.23.1 and Rapier 0.21.0 ran on the same macOS ARM64 host.

- Legacy five-fixture simulation and trace capture. The repeat series of five alternating warmed median pairs was 106.97→107.01, 110.76→108.10, 111.76→109.60, 106.76→110.19 and 118.23→113.70 ms. The median across pairs was 110.76→109.60 ms. An earlier series showed larger host/run variance (119.74→138.38 ms median across three pairs). These local timings do not isolate a small effect.
- Managed two-actor fixture. After 600 warm-up ticks, medians for 4,000 ticks were 196.80→201.24 ms (+2.26%) in five alternating pairs. The final driver snapshot matched exactly. This measures step and snapshot work. Browser draw throughput was not benchmarked.

### Scientific status

All 29 analytical comparisons passed with existing tolerances. The four-rate diagnostic reproduced all 20 Phase 5 runs' traces and metrics when ignoring the package version field. With live automatic shifting, adjacent maximum position residuals at 60→120→240→480 Hz were 0.1590, 0.2629 and 0.2036 m. Explicit fixed gear gave 0.0951, 0.0491 and 0.0241 m. The sampled torque interruption remains a sensitivity in this maneuver.

The full-heave energy residual was +32.19, +11.61 and +4.69 J at 120/240/480 Hz. The isolated damper dissipation checks passed. The split-update continuous energy budget remains open. The model covers four-wheel vehicles on fixed terrain, uses simplified tire and rigid-body geometry, and lacks moving surfaces, ABS, tire relaxation and thermal modeling. There is **no independent empirical validation** or measured holdout error metric. See [VALIDATION.md](../VALIDATION.md).

## Dependency and shipping review

- npm audit reported zero known advisories in the root, UI and clean consumer dependency trees on the review date. Vendor code is outside those npm lockfile checks. GitHub's advisory database returned no records for the queried Rapier npm packages; the two listed Three.js advisories affected versions below 0.137.0 and 0.125.0. The bundled version is 0.186.1. The checks do not cover undisclosed vulnerabilities or assess the safety of arbitrary GLBs. [Three.js XSS advisory](https://github.com/advisories/GHSA-7vvq-7r29-5vg3) · [Three.js DoS advisory](https://github.com/advisories/GHSA-fq6p-x6j3-cmmq)
- CI has read-only contents permission, full-SHA action pins, disabled persisted checkout credentials, no publish or privileged PR workflow, Linux/macOS/Windows Node coverage, and a Linux Chromium job that exercises the local tarball. Hosted CI for this checkout is **pending**. The historical Pages deployment runs are separate. [Workflow](../.github/workflows/ci.yml) · [GitHub Actions security guidance](https://docs.github.com/en/actions/reference/security/secure-use)
- The recorded archive contains 62 files, 2,143,818 compressed B and 6,746,656 unpacked B. The manifest and independently computed SHA-512 agree. The MIT and Apache-2.0 notices are present. Demo GLB, fonts, generated UI and dev tests are outside the package. [Package size and integrity](package-size.md)

## Release decision

`v0.1.0` is the only observed local and remote tag. The remote releases API was empty. `0.2.0-rc.1` therefore gives the new SDK candidate a distinct version and prerelease identifier. The public npm lookup returned HTTP 404 for `drive-physics-lab`. Account access and registry name rights remain to be verified independently before publishing. The local candidate retains `private: true`.

Publication awaits the user's separate approval, hosted CI on the exact reviewed SHA, verification of the final archive after any publish-guard change, and verified npm identity. GitHub private vulnerability reporting is disabled and the [security policy](../SECURITY.md) provides the maintainer profile contact as a fallback. [Approved-release command sequence](RELEASE_CHECKLIST.md) · [Draft notes](releases/0.2.0-rc.1.md) · [npm publish reference](https://docs.npmjs.com/cli/v11/commands/npm-publish/)

The [offline GitHub metadata proposal](GITHUB_METADATA.md) keeps the project name. The [contributor backlog](CONTRIBUTION_OPPORTUNITIES.md) has five tasks at each of beginner, intermediate and advanced level. The [roadmap](../ROADMAP.md) sequences release evidence, integration and teaching, numerical investigations, then independent empirical work.

## Publication-gate follow-up

The follow-up exercised 20,000 post-warm-up spawn/reset/remove cycles per Node process. WASM pages and live native resources stayed stable, and observed RSS entered a narrow range after warm-up. Chromium exposed a separate lifetime problem in its browser process. Each repeated parse of the textured demo GLB retained nine entries in Chromium's blob registry after teardown. The playground's vendored loader now decodes embedded texture blobs directly with `createImageBitmap`. The repeated-load browser regression checks the direct path and verifies that WebGL buffers, textures and vertex arrays return to baseline after switching back to the stock car. Software-rendered Chromium covers this browser path. Apps using their own Three.js loaders remain responsible for loader and GPU lifetimes.
