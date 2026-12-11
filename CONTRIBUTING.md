# Contributing to DrivePhysicsLab

Read the [architecture](ARCHITECTURE.md) and pick a [contribution opportunity](docs/CONTRIBUTION_OPPORTUNITIES.md) or report a reproducible problem. For a proposal affecting the public API, scenario schema or physics formulas, describe the use case, compatibility implications, and verification method before writing a large patch.

## Run the checks

Use Node.js 22 or later. The CI matrix covers Linux (22 and 26), macOS (24) and Windows (24), with a separate Chromium job on Linux.

```sh
npm ci
npm test
npx playwright install chromium
npm run test:browser
npm run test:stress
npm run test:sdk
```

Use `npx playwright install --with-deps chromium` on supported Linux machines if Chromium needs system packages. The packed-SDK test installs pinned dependencies into two fresh temporary projects and needs npm registry access. Pass a specific tarball after `--` to test that archive. To run the browser demo manually, serve this checkout with `python3 -m http.server 8769 --bind 127.0.0.1`.

## Keep changes reproducible

- Include the smallest scenario or test that reproduces the problem. Record the Node or browser version, OS, architecture, tick rate and exact package or revision.
- For physics changes, document assumptions, units, an independent expected value, and tolerance reasoning. Run `npm run test:baseline` and report every changed trace or hash. Separate simulation regression, analytical checks and real-world measurements.
- For public API changes, exercise the normal import path, update declarations and describe migration impact. Check renderer-free installation when changing the core import graph.
- If editing the browser UI sources, install their locked dependencies with `npm --prefix src/lab/ui ci`, run `npm run build:ui`, and smoke-test the built UI.
- Keep changes focused. Document the verification in the pull request, including checks you could not run. Supply license and attribution for any proposed dataset or asset.

Follow the [code of conduct](CODE_OF_CONDUCT.md). Report exploitable issues using the [security policy](SECURITY.md).
