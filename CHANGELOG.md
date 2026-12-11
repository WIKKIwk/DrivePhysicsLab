# Changelog

## 0.2.0-rc.2

- Fixed the scenario CLI to identify the malformed scenario or comparison trace and preserve the original parser diagnostic. Thanks to [@Numxhaux](https://github.com/Numxhaux) for the fix and both regression tests. [PR #10](https://github.com/WIKKIwk/DrivePhysicsLab/pull/10)
- Prepared npm prerelease metadata. The current GitHub SDK download remains available during release review.

## 0.2.0-rc.1

- Added a renderer-independent physics core and a managed fixed-timestep world with multiple independent actors.
- Separated serializable vehicle geometry from Three.js rigs and shared drivetrain control between the browser and headless engine.
- Added versioned scenarios, tick-based commands, replay checks, telemetry and convergence diagnostics.
- Added TypeScript declarations and ESM package entry points for core, Three.js integration, experiments and schemas. Preserved the legacy root API.
- Added scenario resource limits, invalid-input checks for managed worlds, repeat-safe cleanup and local coverage for packed consumers and long-running actor churn.
- Documented analytical verification, numerical sensitivity, and the status of independent empirical validation.
- Fixed retained Chromium blob data when the browser playground repeatedly loads embedded GLB textures.

## 0.1.0

- Initial browser playground with the Mercedes-Benz 300 SL Gullwing, vehicle setup controls, user GLB import and a legacy single-vehicle Three.js API.
- GitHub Pages deployment and English UI landed on the development branch after this tag.

[View the v0.1.0 tag](https://github.com/WIKKIwk/DrivePhysicsLab/tree/v0.1.0)
