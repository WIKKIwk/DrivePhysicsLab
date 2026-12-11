# VehicleGeometry v1

`createVehicleGeometry()` returns JSON data for the reference car. Pass `rig.geometry` from `prepareLabVehicle()` or `prepareMappedVehicle()` to produce the same contract for a GLB. `SimulationWorld.spawnVehicle()` validates geometry before creating the Rapier actor. The versioned form is described in the [VehicleGeometry schema](../schemas/vehicle-geometry-v1.schema.json). `JSON.parse(JSON.stringify(geometry))` can be passed directly to the managed API.

| Field | Meaning |
|---|---|
| `schemaVersion` | Version `1`. |
| `wheelbase`, `originHeight`, `radius`, `restLength` | Metres. Wheelbase, chassis origin above the model datum, reference radius and unloaded suspension length. |
| `wheels` | Exactly `FL`, `FR`, `RL`, `RR`, with matching `id` and `front` fields. Wheel `x`, `y`, `z` are chassis-local suspension hardpoints in metres. Radius and effective width are in metres. |
| `chassisColliders` | Rounded convex hulls in chassis space. `pointsM` contains XYZ triples and `radiusM` is the rounding radius. |
| `frontArea`, `sideArea` | Frontal and side projected area in m². |
| `bodyScale` | Dimensionless axis scale used by the reference inertia approximation. |
| `steeringRatio` | Dimensionless steering-wheel animation ratio retained for the Three.js adapter. |
| `archAngleStep`, `archLengths`, `archSteering` | Optional per-wheel table. `archAngleStep` is radians per sample, `archLengths` is minimum suspension length in metres, and the middle sample is at zero steering. `archSteering` gives the supported minimum and maximum in radians. |

The local frame is right-handed with **+Y up, −Z forward and +X right**. Mesh measurement and arch-table generation are part of the Three.js adapter. The physics core reads numeric hardpoints and the resulting table. The default rig-fitting procedure uses the reference sag and bump-stop setup when deriving clearance. Changing runtime tuning uses the fitted geometry as supplied.

Geometry, tuning and rendering have separate lifetimes. Put mass, springs, drivetrain, power, friction and aerodynamic coefficients in `tuning`. Keep mesh nodes and visual pivots on the rig. Existing measurement objects from the Three.js adapter and the legacy `CAR` export are accepted by the normalizer. The versioned output resolves chassis hulls and wheel dimensions and omits the legacy geometry mass field.
