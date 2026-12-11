# Local SDK tarball size

`npm pack --json --pack-destination artifacts/publication-gate` produced `drive-physics-lab-0.2.0-rc.1.tgz`.

| Component | Bytes |
| --- | ---: |
| Compressed tarball | 2,143,818 |
| Unpacked total, 62 files | 6,746,656 |
| Rapier JavaScript and embedded WASM | 4,340,292 |
| Bundled Three.js modules for legacy root | 2,120,885 |
| SDK modules, declarations, notices, scenario fixtures and documentation | 285,479 |

The previous `0.1.0` local SDK tarball used 2,139,873 compressed bytes and 6,735,056 unpacked bytes with 59 files. The three new files contain shared control validation, the changelog and the security policy.

The candidate integrity is `sha512-CV7PGMz1nHFYUwptuUyXzN7o9nbQ+fISEMPPuSGKtgpRvvrUxw/HHjRKxRIXU2hdxh2CSzUlv7zPAk+GJdNINw==`. Compare the manifest in `artifacts/publication-gate/pack.json` against a hash of the actual archive.

The archive includes the project MIT license and the Apache-2.0 and MIT vendor licenses. Demo assets, the screenshot, fonts, generated UI, browser lab HTML, development tests and the Rapier source map stay outside the archive. The installed browser consumer loads Rapier without an external WASM URL and uses its own Three.js module.

Run `npm run test:sdk -- artifacts/publication-gate/drive-physics-lab-0.2.0-rc.1.tgz` to reinstall the archive in both consumers. See the [readiness report](RELEASE_READINESS.md) for benchmark conditions and the [release checklist](RELEASE_CHECKLIST.md) for the post-approval archive.
