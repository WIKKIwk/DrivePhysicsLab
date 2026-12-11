import { measureAeroShape } from './aero-shape.mjs';
import { LAB_VEHICLE_DEFAULTS } from './lab-vehicle-dynamics.mjs';
import { fitWheelArches } from './wheel-arch.mjs';
import { CAR } from '../shared/physics.mjs';

export function createVehicleRig(THREE) {
  const referenceBodySize = { x: 1.988, y: 1.480, z: 4.744 };
  const referenceSteeringCenter = [-.365, .875, -.545];

  function prepareLabVehicle(model, profile) {
    profile.prepare?.(model);
    const root = new THREE.Group();
    root.name = profile.name;
    root.add(model);
    const bounds = new THREE.Box3().setFromObject(model);
    const size = bounds.getSize(new THREE.Vector3());
    const center = bounds.getCenter(new THREE.Vector3());
    model.position.sub(center.setY(bounds.min.y));
    root.updateMatrixWorld(true);
    model.traverse(node => {
      if (node.isMesh) node.castShadow = node.receiveShadow = true;
    });
    const airflowShape = measureAeroShape(root, size, THREE);

    // Profiles list the four wheel nodes in front-left, front-right, rear-left,
    // rear-right order, with model axes in metres and the bonnet toward -Z.
    if (profile.wheels.length !== 4 || new Set(profile.wheels).size !== 4) {
      throw new Error('The model needs four separate wheels.');
    }
    const measuredWheels = [];
    const wheels = profile.wheels.map((name, index) => {
      const node = typeof name === 'string' ? model.getObjectByName(name) : name;
      if (!node) throw new Error('Wheel not found: ' + name);
      const tire = new THREE.Box3().setFromObject(node, true);
      const tireSize = tire.getSize(new THREE.Vector3());
      if (tireSize.x <= 0 || tireSize.y <= 0) throw new Error('Could not measure wheel: ' + name);
      const pivot = new THREE.Group();
      pivot.position.copy(tire.getCenter(new THREE.Vector3()));
      const { x, y, z } = pivot.position;
      measuredWheels.push({ x, y, z, front: index < 2, width: tireSize.x, radius: tireSize.y / 2 });
      const spin = new THREE.Group();
      root.add(pivot);
      pivot.add(spin);
      spin.attach(node);
      const brakes = profile.brakes?.[index];
      if (brakes) {
        // Both parts follow suspension and steering. Only the disc spins with the wheel.
        spin.attach(model.getObjectByName(brakes.disc));
        pivot.attach(model.getObjectByName(brakes.caliper));
      }
      return { pivot, spin, rim: profile.prepareRim?.(node) };
    });
    const [frontLeft, frontRight, rearLeft, rearRight] = measuredWheels;
    const wheelbase = (rearLeft.z + rearRight.z - frontLeft.z - frontRight.z) / 2;
    if (wheelbase <= 0 || frontLeft.x >= frontRight.x || rearLeft.x >= rearRight.x) {
      throw new Error('Check the front/rear and left/right wheel assignments.');
    }
    const radius = measuredWheels.reduce((sum, wheel) => sum + wheel.radius, 0) / 4;
    const baseGeometry = profile.geometry ?? {
      ...CAR,
      wheelbase,
      originHeight: CAR.originHeight + radius - CAR.radius,
      radius,
      wheels: measuredWheels.map(wheel => ({ ...wheel, y: wheel.y - radius })),
      bodyScale: { x: size.x / referenceBodySize.x, y: size.y / referenceBodySize.y, z: size.z / referenceBodySize.z },
    };

    const geometry = {
      ...baseGeometry,
      wheels: fitWheelArches(model, wheels, measuredWheels, baseGeometry, LAB_VEHICLE_DEFAULTS, profile.archPaint, THREE),
      frontArea: airflowShape.frontArea,
      sideArea: airflowShape.sideArea,
    };
    const steeringWheel = new THREE.Group();
    const cabinOffset = new THREE.Vector3();
    if (profile.steering) {
      const parts = profile.steering.nodes.map(name => model.getObjectByName(name));
      if (parts.some(part => !part)) throw new Error('Could not find the steering wheel in the model.');
      const base = new THREE.Group();
      if (profile.steering.center) base.position.fromArray(profile.steering.center);
      else {
        const steeringBounds = new THREE.Box3();
        for (const part of parts) steeringBounds.expandByObject(part);
        steeringBounds.getCenter(base.position);
      }
      cabinOffset.copy(base.position).sub(new THREE.Vector3(...referenceSteeringCenter));
      base.rotation.x = profile.steering.tilt ?? 0;
      root.add(base);
      base.add(steeringWheel);
      for (const part of parts) {
        part.visible = true;
        steeringWheel.attach(part);
      }
    }
    const cabinEye = profile.cabinEye ? new THREE.Vector3().fromArray(profile.cabinEye) : null;
    return { root, wheels, geometry, steeringWheel, cabinOffset, cabinEye, airflowShape };
  }

  function prepareMappedVehicle(scene, wheels, name = scene.name) {
    if (wheels.length !== 4 || wheels.some(node => !node) || new Set(wheels).size !== 4) {
      throw new Error('Select a separate wheel for each corner.');
    }
    for (const wheel of wheels) {
      for (let parent = wheel.parent; parent; parent = parent.parent) {
        if (wheels.includes(parent)) throw new Error('The selected wheel nodes are nested inside one another.');
      }
    }
    const [fl, fr, rl, rr] = wheels.map(node => new THREE.Box3().setFromObject(node, true).getCenter(new THREE.Vector3()));
    const forward = fl.clone().add(fr).sub(rl).sub(rr);
    const turn = Math.atan2(forward.x, -forward.z);
    const wrapper = new THREE.Group();
    wrapper.rotation.y = turn;
    wrapper.add(scene);
    const rig = prepareLabVehicle(wrapper, { name, wheels });
    // Imported cars can place the driver on either side and at a different height.
    const steeringName = /^(?:steering[ _-]?wheel|steer[ _-]hr|rul)(?:[._ -]\d+)?$/i;
    scene.traverse(node => {
      if (rig.cabinEye || !steeringName.test(node.name)) return;
      const bounds = new THREE.Box3().setFromObject(node, true);
      const size = bounds.getSize(new THREE.Vector3());
      if (size.x < .22 || size.x > .60 || size.y < .18 || size.y > .60 || size.z > .45) return;
      rig.cabinEye = bounds.getCenter(new THREE.Vector3()).add(new THREE.Vector3(0, .30, .48));
    });
    return rig;
  }

  const modelOffset = new THREE.Vector3();

  function syncVehicleModel(visual, vehicle, frameSeconds = 0) {
    const { root: car, wheels, steeringWheel, geometry } = visual;
    car.quaternion.copy(vehicle.rotation);
    modelOffset.set(0, -geometry.originHeight, 0).applyQuaternion(car.quaternion);
    car.position.set(vehicle.x, vehicle.y, vehicle.z).add(modelOffset);
    steeringWheel.rotation.z = vehicle.steer * geometry.steeringRatio;
    for (const [index, { pivot, spin, rim }] of wheels.entries()) {
      const wheel = vehicle.wheelState[index];
      pivot.position.y = geometry.originHeight + (geometry.wheels[index].y ?? 0) - wheel.length;
      pivot.rotation.y = wheel.steering;
      spin.rotation.x = wheel.rotation;
      if (rim) {
        // Above half a spoke pitch per frame the repeated spokes alias, even
        // appearing stationary at whole pitches. Hysteresis avoids flicker.
        const travel = Math.abs(wheel.omega) * frameSeconds;
        rim.blurred.visible = travel > rim.spokePitch * (rim.blurred.visible ? .4 : .5);
        rim.sharp.visible = !rim.blurred.visible;
      }
    }
  }

  return { prepareLabVehicle, prepareMappedVehicle, syncVehicleModel };
}
