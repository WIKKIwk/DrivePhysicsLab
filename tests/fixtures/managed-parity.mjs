import { RAPIER, createSimulationWorld } from '../../core.mjs';

export async function managedParityTrace() {
  const world = await createSimulationWorld({ terrain: [
    { collider: RAPIER.ColliderDesc.cuboid(100, .2, 100).setTranslation(0, -.2, 0) },
  ] });
  try {
    world.spawnVehicle('first', { spawn: { x: -8 }, tuning: { engineMode: 'rated', drivetrain: 'rwd' } });
    world.spawnVehicle('second', { spawn: { x: 8 } });
    const checkpoints = [];
    for (let tick = 1; tick <= 720; tick++) {
      const first = tick <= 120 ? {} : tick < 600 ? { gas: true, turn: tick < 360 ? 0 : .3 } : { brake: true };
      const second = tick > 280 && tick < 530 ? { gas: true, turn: -.2 } : { brake: tick >= 530 };
      const result = world.step({ first, second });
      if (tick % 60 === 0) checkpoints.push(result.vehicles.map(car => ({
        id: car.id, tick: car.tick, contacts: car.grounded,
        positionM: [car.x, car.y, car.z], speedMps: car.speed, yawRad: car.yaw,
        wheelLoadN: car.wheelState.map(wheel => wheel.load),
        wheelSlip: car.wheelState.map(wheel => wheel.slipRatio),
      })));
    }
    return checkpoints;
  } finally {
    world.dispose();
  }
}

export async function managedGearTrace() {
  const world = await createSimulationWorld({ terrain: [
    { collider: RAPIER.ColliderDesc.cuboid(300, .2, 300).setTranslation(0, -.2, 0) },
  ] });
  try {
    world.spawnVehicle('rated', { automaticShift: true, tuning: { engineMode: 'rated', drivetrain: 'rwd' } });
    const events = [];
    let gear = 0;
    for (let tick = 1; tick <= 960; tick++) {
      const [vehicle] = world.step({ rated: { gas: tick > 120 } }).vehicles;
      if (vehicle.gear !== gear) {
        gear = vehicle.gear;
        events.push({ tick, gear });
      }
    }
    return events;
  } finally {
    world.dispose();
  }
}
