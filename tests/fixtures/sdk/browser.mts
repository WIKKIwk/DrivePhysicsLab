import { BoxGeometry, CylinderGeometry, Group, HemisphereLight, Mesh, MeshStandardMaterial,
  PerspectiveCamera, Quaternion, Scene, WebGLRenderer } from 'three';
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RAPIER, createSimulationWorld, createVehicleGeometry, type VehicleSnapshot } from 'drive-physics-lab/core';
import { prepareMappedVehicle, syncVehicleModel, VehicleInterpolation, type ThreeVehicleRig } from 'drive-physics-lab/three';

// The consumer owns this GLB and both its loader and scene classes.
const custom = new Group();
const paint = new MeshStandardMaterial({ color: '#7bcad0' });
const rubber = new MeshStandardMaterial({ color: '#222222' });
const body = new Mesh(new BoxGeometry(1.36, .52, 3.9), paint);
body.position.y = .62;
custom.add(body);
const names = ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'];
for (const [i, name] of names.entries()) {
  const wheel = new Mesh(new CylinderGeometry(.32, .32, .2, 20), rubber);
  wheel.name = name;
  wheel.rotation.z = Math.PI / 2;
  wheel.position.set(i % 2 ? .8 : -.8, .32, i < 2 ? -1.28 : 1.28);
  custom.add(wheel);
}
const binary = await new GLTFExporter().parseAsync(custom, { binary: true });
if (!(binary instanceof ArrayBuffer)) throw new Error('Expected a custom binary GLB.');
const loader = new GLTFLoader();
const scene = new Scene();
scene.add(new HemisphereLight(0xffffff, 0x707080, 2));
const world = await createSimulationWorld({ terrain: [
  { collider: RAPIER.ColliderDesc.cuboid(70, .2, 70).setTranslation(0, -.2, 0) },
] });
const rigs = new Map<string, ThreeVehicleRig>();
for (const [id, x] of [['first', -5], ['second', 5]] as const) {
  const { scene: source } = await loader.parseAsync(binary, '');
  const nodes = names.map(name => {
    const node = source.getObjectByName(name);
    if (!node) throw new Error(name);
    return node;
  });
  const rig = prepareMappedVehicle(source, nodes, 'Consumer-owned GLB');
  if (!(rig.root instanceof Group) || rig.wheels.some(wheel => !(wheel.pivot instanceof Group))) {
    throw new Error('Adapter did not use the consumer Three.js instance.');
  }
  scene.add(rig.root);
  world.spawnVehicle(id, { spawn: { x }, geometry: createVehicleGeometry(rig.geometry) });
  rigs.set(id, rig);
}
if (!(new VehicleInterpolation().pose.rotation instanceof Quaternion)) {
  throw new Error('Interpolation did not use the consumer Three.js instance.');
}
let snapshots: readonly VehicleSnapshot[] = [];
for (let tick = 0; tick < 240; tick++) snapshots = world.step(tick < 120 ? {} : { first: { gas: true } }).vehicles;
if (snapshots[0].speed < 2 || Math.abs(snapshots[1].speed) > .1 || snapshots.some(car => car.grounded !== 4)) {
  throw new Error('Two-vehicle control did not remain independent.');
}
for (const state of snapshots) {
  const rig = rigs.get(state.id);
  if (!rig) throw new Error(`Unknown actor ${state.id}`);
  syncVehicleModel(rig, state);
}
const camera = new PerspectiveCamera(50, 1, .1, 100);
camera.position.set(6, 8, 12);
camera.lookAt(0, 0, -3);
const renderer = new WebGLRenderer();
renderer.setSize(200, 200);
document.body.append(renderer.domElement);
renderer.render(scene, camera);
if (renderer.info.render.calls === 0) throw new Error('No draw calls from the installed SDK rigs.');
renderer.dispose();
world.dispose();
document.body.dataset.sdk = 'passed';
