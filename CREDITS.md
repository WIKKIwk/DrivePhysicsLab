# Credits

## Mercedes-Benz 300 SL Gullwing

[Mercedes-Benz 300SL Gullwing - www.vecarz.com](https://sketchfab.com/3d-models/mercedes-benz-300sl-gullwing-wwwvecarzcom-65edd5814c9842bb9c769388d13fa27f) by [vecarz (@heynic)](https://sketchfab.com/heynic), credited in the playground as Nic Cheung, licensed under [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/). The demo uses an adapted GLB with scale and orientation adjustments, wheel and steering pivots, and a calibrated cabin camera. The model and textures retain their CC BY 4.0 license.

## Dependencies

| Component | License |
| --- | --- |
| [Three.js](https://github.com/mrdoob/three.js) 0.186.1 | [MIT](vendor/LICENSE) |
| [Rapier JS](https://github.com/dimforge/rapier.js) 0.21.0 | [Apache-2.0](vendor/rapier/LICENSE) |
| [Geist and Geist Mono](https://github.com/vercel/geist-font) | [SIL Open Font License 1.1](assets/fonts/geist-LICENSE.txt) |
| [shadcn/ui](https://github.com/shadcn-ui/ui) | [MIT](src/lab/ui/LICENSE.shadcn.txt) |
| React, Radix UI, Lucide, Tailwind CSS and other bundled UI dependencies | [Third-party notices](src/lab/ui/THIRD_PARTY_NOTICES.txt) |

The playground vendors Three.js’s MIT-licensed [GLTFLoader](vendor/examples/jsm/loaders/GLTFLoader.js) with a local patch that decodes embedded textures directly as image bitmaps. The npm adapter uses the consuming application’s Three.js loader.

DrivePhysicsLab source code is under the [MIT License](LICENSE).
