import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RAPIER, createSimulationWorld, createVehicleGeometry } from 'drive-physics-lab/core';
import { prepareMappedVehicle, syncVehicleModel } from 'drive-physics-lab/three';

export async function addCars(scene, glbUrl, wheelNames) {
  const collider = RAPIER.ColliderDesc.cuboid(100, .2, 100).setTranslation(0, -.2, 0);
  const world = await createSimulationWorld({ terrain: [{ collider }] });
  const loader = new GLTFLoader();
  try {
    const rigs = new Map();
    for (const [id, x] of [['blue', -3], ['red', 3]]) {
      const { scene: model } = await loader.loadAsync(glbUrl);
      const rig = prepareMappedVehicle(model, wheelNames.map(name => model.getObjectByName(name)), id);
      rigs.set(id, rig);
      world.spawnVehicle(id, { spawn: { x }, geometry: createVehicleGeometry(rig.geometry), automaticShift: true });
    }
    for (const rig of rigs.values()) scene.add(rig.root);
    return { world, advance(inputs) {
      const frame = world.step(inputs);
      for (const actor of frame.vehicles) syncVehicleModel(rigs.get(actor.id), actor);
      return frame;
    }, dispose() {
      for (const rig of rigs.values()) rig.root.removeFromParent();
      world.dispose();
    } };
  } catch (error) {
    world.dispose();
    throw error;
  }
}
