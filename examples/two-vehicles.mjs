import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { DEFAULT_VEHICLE, LAB_VEHICLE_MODELS, RAPIER, createSimulationWorld, prepareLabVehicle, syncVehicleModel } from '../index.mjs';

const status = document.getElementById('status');
const scene = new THREE.Scene();
scene.background = new THREE.Color('#b9d3e5');
scene.add(new THREE.HemisphereLight('#eff7ff', '#474757', 2.6), new THREE.GridHelper(220, 110));
const keyLight = new THREE.DirectionalLight('#fff4e5', 2.1);
keyLight.position.set(-6, 12, 8);
scene.add(keyLight);
const camera = new THREE.PerspectiveCamera(48, 1, .05, 300);

try {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  document.body.append(renderer.domElement);
  function resize() {
    const height = Math.max(1, innerHeight - document.querySelector('header').offsetHeight);
    renderer.setSize(innerWidth, height);
    camera.aspect = innerWidth / height;
    camera.updateProjectionMatrix();
  }
  window.addEventListener('resize', resize);
  resize();

  const world = await createSimulationWorld({ terrain: [
    { collider: RAPIER.ColliderDesc.cuboid(110, .1, 110).setTranslation(0, -.1, 0) },
  ] });
  const profile = LAB_VEHICLE_MODELS[DEFAULT_VEHICLE];
  const { scene: model } = await new GLTFLoader().loadAsync(profile.asset);
  const rigs = new Map();
  for (const [id, x, controls] of [
    ['first', -4.5, ['KeyW', 'KeyS', 'KeyA', 'KeyD']],
    ['second', 4.5, ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']],
  ]) {
    const visual = prepareLabVehicle(model.clone(), profile);
    const snapshot = world.spawnVehicle(id, { geometry: visual.geometry, spawn: { x } });
    scene.add(visual.root);
    rigs.set(id, { visual, controls, snapshot, speed: document.getElementById(`${id}-speed`) });
  }

  const keys = new Set();
  window.addEventListener('keydown', event => {
    if (event.code.startsWith('Arrow')) event.preventDefault();
    if (!event.repeat && (event.code === 'KeyR' || event.code === 'KeyT')) {
      const id = event.code === 'KeyR' ? 'first' : 'second';
      rigs.get(id).snapshot = world.resetVehicle(id);
    }
    keys.add(event.code);
  });
  window.addEventListener('keyup', event => keys.delete(event.code));
  window.addEventListener('blur', () => keys.clear());

  const target = new THREE.Vector3();
  let previousTime, accumulator = 0;
  renderer.setAnimationLoop(now => {
    const elapsed = previousTime === undefined ? 0 : Math.min(.1, (now - previousTime) / 1000);
    previousTime = now;
    accumulator += elapsed;
    const inputs = Object.fromEntries(Array.from(rigs, ([id, { controls: [gas, brake, left, right] }]) => [id, {
      gas: keys.has(gas), brake: keys.has(brake), turn: Number(keys.has(left)) - Number(keys.has(right)),
    }]));
    while (accumulator >= world.tickSeconds) {
      for (const snapshot of world.step(inputs).vehicles) rigs.get(snapshot.id).snapshot = snapshot;
      accumulator -= world.tickSeconds;
    }
    target.set(0, 0, 0);
    for (const { visual, snapshot, speed } of rigs.values()) {
      syncVehicleModel(visual, snapshot, elapsed);
      speed.value = Math.round(Math.abs(snapshot.speed) * 3.6) + ' km/h';
      target.x += snapshot.x / rigs.size;
      target.z += snapshot.z / rigs.size;
    }
    camera.position.set(target.x + 8, 11, target.z + 14);
    camera.lookAt(target);
    renderer.render(scene, camera);
  });
  status.value = 'Ready';
} catch (error) {
  status.value = 'The two-vehicle example could not start.';
  console.error(error);
}
