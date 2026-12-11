import { CAR, PHYSICS_TICK_SECONDS, PhysicsVehicle, RAPIER, createWorld, initPhysics } from './physics.mjs';
import { LabVehicleDynamics } from '../lab/lab-vehicle-dynamics.mjs';
import { DrivetrainControl } from './drivetrain-control.mjs';
import { createVehicleGeometry } from './vehicle-geometry.mjs';
import { isFiniteF32, validateVehicleInput, validateVehicleTuning } from './vehicle-controls.mjs';

function checkedSpawn(spawn) {
  if (!spawn || ![null, Object.prototype].includes(Object.getPrototypeOf(spawn))) throw new TypeError('Spawn must be a plain object.');
  const { x = 0, y = 0, z = 0, yaw = 0 } = spawn;
  if (![x, y, z, yaw].every(isFiniteF32)) throw new TypeError('Spawn coordinates and yaw must be finite.');
  return { x, y, z, yaw };
}

function vehicleSnapshot(actor, tick, event) {
  const { id, vehicle } = actor;
  const { x, y, z, rotation, velocity, yaw, pitch, roll, speed, sideSpeed, steer, grounded, distance } = vehicle;
  const wheelState = vehicle.wheelState.map((pose, index) => {
    const { omega, load, damperForce, slipRatio, slipAngle, longitudinalForce, lateralForce } = vehicle.dynamics.wheels[index];
    return Object.freeze({ ...pose, omega, load, damperForce, slipRatio, slipAngle, longitudinalForce, lateralForce });
  });
  return Object.freeze({ id, tick, x, y, z, yaw, pitch, roll, speed, sideSpeed, steer, grounded, distance,
    rotation: Object.freeze({ ...rotation }), velocity: Object.freeze({ ...velocity }),
    wheelState: Object.freeze(wheelState), event: Object.freeze(event),
    gear: actor.drivetrain?.shift.gear ?? null, driveScale: actor.drivetrain?.shift.driveScale ?? null,
  });
}

export class SimulationWorld {
  #world;
  #events;
  #ground = new Set();
  #actors = new Map();
  #owners = new Map();
  #tick = 0;
  #dt;
  #stepping = false;
  #disposed = false;

  constructor({ tickHz = 1 / PHYSICS_TICK_SECONDS, terrain = [] } = {}) {
    if (!Number.isSafeInteger(tickHz) || tickHz <= 0) throw new RangeError('tickHz must be a positive integer.');
    this.#dt = 1 / tickHz;
    this.#world = createWorld();
    this.#world.timestep = this.#dt;
    try {
      for (const { collider: description, surface = 'paved' } of terrain) {
        if (!(description instanceof RAPIER.ColliderDesc)) throw new TypeError('Terrain needs a Rapier ColliderDesc.');
        if (surface !== 'paved' && surface !== 'dirt') throw new RangeError(`Unknown terrain surface: ${surface}`);
        const ground = this.#world.createCollider(description);
        if (ground.isSensor()) throw new TypeError('Terrain colliders must be solid.');
        ground.userData = { surface };
        this.#ground.add(ground.handle);
      }
      // Rapier 0.21 populates the raycast broad phase during integration.
      // Publish immutable terrain once, before any actor or tick exists.
      if (this.#ground.size) this.#world.step();
      this.#events = new RAPIER.EventQueue(true);
    } catch (error) {
      this.#world.free();
      throw error;
    }
  }

  get tick() { return this.#tick; }
  get time() { return this.#tick * this.#dt; }
  get tickSeconds() { return this.#dt; }

  #atBoundary() {
    if (this.#disposed) throw new Error('SimulationWorld has been disposed.');
    if (this.#stepping) throw new Error('SimulationWorld operations require a tick boundary.');
  }

  #actor(id) {
    const actor = this.#actors.get(id);
    if (!actor) throw new RangeError(`Unknown vehicle ID: ${id}`);
    return actor;
  }

  spawnVehicle(id, { spawn = {}, geometry = CAR, tuning = {}, automaticShift = false } = {}) {
    this.#atBoundary();
    if (typeof id !== 'string' || !id.trim()) throw new TypeError('Vehicle ID must be a non-empty string.');
    if (this.#actors.has(id)) throw new RangeError(`Vehicle ID already exists: ${id}`);
    if (typeof automaticShift !== 'boolean') throw new TypeError('automaticShift must be a boolean.');
    const start = checkedSpawn(spawn);
    const settings = validateVehicleTuning(tuning);
    const dynamics = new LabVehicleDynamics(createVehicleGeometry(geometry));
    const vehicle = new PhysicsVehicle(this.#world, start, { dynamics, tuning: settings, managed: true });
    const drivetrain = automaticShift ? new DrivetrainControl() : null;
    const actor = { id, vehicle, drivetrain, spawn: start };
    actor.snapshot = vehicleSnapshot(actor, this.#tick, { impact: 0, collision: 0, acceleration: 0 });
    this.#actors.set(id, actor);
    for (const collider of [...vehicle.colliders, ...vehicle.tyres]) this.#owners.set(collider.handle, actor);
    return actor.snapshot;
  }

  getVehicleSnapshot(id) {
    return this.#actor(id).snapshot;
  }

  resetVehicle(id, spawn) {
    this.#atBoundary();
    const actor = this.#actor(id);
    actor.vehicle.resetState(spawn === undefined ? actor.spawn : checkedSpawn(spawn));
    actor.drivetrain?.reset(actor.vehicle);
    actor.snapshot = vehicleSnapshot(actor, this.#tick, { impact: 0, collision: 0, acceleration: 0 });
    return actor.snapshot;
  }

  removeVehicle(id) {
    this.#atBoundary();
    const { vehicle } = this.#actor(id);
    for (const collider of [...vehicle.colliders, ...vehicle.tyres]) this.#owners.delete(collider.handle);
    vehicle.dispose();
    this.#actors.delete(id);
  }

  #acceptsGround = collider => this.#ground.has(collider.handle);

  step(inputs = {}) {
    this.#atBoundary();
    if (!inputs || typeof inputs !== 'object' || ![null, Object.prototype].includes(Object.getPrototypeOf(inputs))) throw new TypeError('Inputs must be an object keyed by vehicle ID.');
    this.#stepping = true;
    try {
      for (const id of Object.keys(inputs)) this.#actor(id);
      const dt = this.#dt;
      const steps = Array.from(this.#actors.values(), actor => {
        const { id, vehicle } = actor;
        const input = Object.hasOwn(inputs, id) ? validateVehicleInput(inputs[id], `Input for ${id}`) : {};
        return { actor, input, previousX: vehicle.x, previousZ: vehicle.z, prepared: null, suspension: null, tires: null };
      });

      for (const step of steps) {
        const { vehicle, drivetrain } = step.actor;
        step.prepared = vehicle.prepareStep(dt, drivetrain?.controls(step.input) ?? step.input);
        step.suspension = vehicle.dynamics.prepareSuspension(vehicle, dt, this.#acceptsGround);
      }
      for (const { actor: { vehicle }, suspension } of steps) vehicle.dynamics.applySuspension(vehicle, dt, suspension);
      // The tire solver samples the velocity produced by the normal impulses.
      for (const step of steps) {
        const { vehicle } = step.actor;
        step.tires = vehicle.dynamics.prepareTires(vehicle, dt, step.prepared, step.suspension.contacts);
      }
      for (const { actor: { vehicle }, tires } of steps) vehicle.dynamics.applyTires(vehicle, dt, tires);

      this.#world.step(this.#events);
      this.#tick++;

      const collisions = [], vehicleImpacts = new Map();
      this.#events.drainContactForceEvents(event => {
        const a = this.#owners.get(event.collider1());
        const b = this.#owners.get(event.collider2());
        if (a === b) return;
        const force = event.totalForce();
        const horizontalImpulse = Math.hypot(force.x, force.z) * dt;
        for (const actor of [a, b]) {
          if (!actor) continue;
          const impact = horizontalImpulse / actor.vehicle.chassis.mass();
          vehicleImpacts.set(actor, Math.max(vehicleImpacts.get(actor) ?? 0, impact));
        }
        collisions.push(Object.freeze({ a: a?.id ?? null, b: b?.id ?? null, forceN: event.totalForceMagnitude() }));
      });

      const vehicles = steps.map(({ actor, prepared, input, previousX, previousZ }) => {
        const { vehicle } = actor;
        const event = vehicle.finishStep(dt, prepared, vehicleImpacts.get(actor) ?? 0);
        vehicle.distance += Math.hypot(vehicle.x - previousX, vehicle.z - previousZ);
        actor.drivetrain?.step(dt, vehicle, input);
        actor.snapshot = vehicleSnapshot(actor, this.#tick, event);
        return actor.snapshot;
      });
      return Object.freeze({ tick: this.#tick, time: this.time,
        vehicles: Object.freeze(vehicles), collisions: Object.freeze(collisions) });
    } finally {
      this.#stepping = false;
    }
  }

  dispose() {
    if (this.#disposed) return;
    this.#atBoundary();
    for (const id of this.#actors.keys()) this.removeVehicle(id);
    this.#events.free();
    this.#world.free();
    this.#ground.clear();
    this.#owners.clear();
    this.#events = null;
    this.#world = null;
    this.#disposed = true;
  }
}

export async function createSimulationWorld(options) {
  await initPhysics();
  return new SimulationWorld(options);
}
