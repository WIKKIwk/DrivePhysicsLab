import RAPIER from '../../vendor/rapier/dist/rapier.mjs';
import {clamp} from './core.mjs';
import { CAR } from './vehicle-geometry.mjs';

export {RAPIER, CAR};
let initialized;
export const initPhysics=()=>initialized??=(RAPIER.init());
export const HIGH_SPEED_STEERING_KPH=Object.freeze({start:60,full:100});
export const PHYSICS_TICK_SECONDS = 1 / 120;
export const SOLVER_SETTINGS = Object.freeze({
  gravityMps2: Object.freeze({ x: 0, y: -9.81, z: 0 }),
  worldSolverIterations: 8, maxCcdSubsteps: 4, vehicleAdditionalSolverIterations: 4,
});
const identity={x:0,y:0,z:0,w:1};
const dot=(a,b)=>a.x*b.x+a.y*b.y+a.z*b.z;
export function rotate(v,q){const tx=2*(q.y*v.z-q.z*v.y),ty=2*(q.z*v.x-q.x*v.z),tz=2*(q.x*v.y-q.y*v.x);return {x:v.x+q.w*tx+q.y*tz-q.z*ty,y:v.y+q.w*ty+q.z*tx-q.x*tz,z:v.z+q.w*tz+q.x*ty-q.y*tx};}
export function createWorld(){const world=new RAPIER.World({...SOLVER_SETTINGS.gravityMps2});world.timestep=PHYSICS_TICK_SECONDS;world.numSolverIterations=SOLVER_SETTINGS.worldSolverIterations;world.integrationParameters.maxCcdSubsteps=SOLVER_SETTINGS.maxCcdSubsteps;return world;}

export class PhysicsVehicle {
  #disposed = false;

  #assertActive() {
    if (this.#disposed) throw new Error('PhysicsVehicle has been disposed.');
  }

  constructor(world,spawn,{dynamics,tuning={},managed=false}={}){
    if (!dynamics) throw new TypeError("PhysicsVehicle needs a LabVehicleDynamics instance.");
    this.world=world;
    this.dynamics=dynamics;
    this.geometry=dynamics.geometry;
    const {wheels,mass=CAR.mass,radius,restLength}=this.geometry;
    this.tuning={...dynamics.defaults};
    const bodyShapes=dynamics.bodyShapes();
    this.chassis=world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setCanSleep(false).setCcdEnabled(true).setLinearDamping(.025).setAngularDamping(.5).setAdditionalSolverIterations(SOLVER_SETTINGS.vehicleAdditionalSolverIterations).setAdditionalMassProperties(mass,{x:0,y:0,z:0},{x:2400,y:2600,z:580},identity));
    try {
      this.events=managed ? null : new RAPIER.EventQueue(true);
      const shell=desc=>desc.setDensity(0).setFriction(dynamics.bodyFriction??.16).setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min).setRestitution(.12).setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Max).setActiveEvents(RAPIER.ActiveEvents.CONTACT_FORCE_EVENTS).setContactForceEventThreshold(1500);
      this.colliders=bodyShapes.map(shape=>world.createCollider(shell(shape),this.chassis));
      // Inner tyre cores catch vertical kerbs. Staying inside the tread radius
      // lets ordinary bumps load the spring instead of striking the chassis.
      this.tyres=wheels.map(w=>{
        const scale=(w.radius??radius)/CAR.radius;
        const halfWidth=w.width===undefined ? .07 : w.width*.27;
        return world.createCollider(RAPIER.ColliderDesc.roundCylinder(halfWidth,.236*scale,.024*scale).setRotation({x:0,y:0,z:Math.SQRT1_2,w:Math.SQRT1_2}).setTranslation(w.x,(w.y??0)-.29,w.z).setDensity(0).setFriction(0).setFrictionCombineRule(RAPIER.CoefficientCombineRule.Min).setRestitution(.04),this.chassis);
      });
      this.chassis.recomputeMassPropertiesFromColliders();
      this.controller=world.createVehicleController(this.chassis);this.controller.indexUpAxis=1;this.controller.setIndexForwardAxis=2;
      // Underdamped bump/rebound response absorbs a landing, then allows one
      // gentle rebound and a smaller settling cycle before returning to rest.
      // Extra unloaded length preserves ride height under the actual car mass.
      for(const [i,w]of wheels.entries()){this.controller.addWheel({x:w.x,y:w.y??0,z:w.z},{x:0,y:-1,z:0},{x:-1,y:0,z:0},restLength,w.radius??radius);this.controller.setWheelMaxSuspensionTravel(i,.23);this.controller.setWheelMaxSuspensionForce(i,14000);}
      this.setTuning(tuning);
      this.wheelState=wheels.map(()=>({length:restLength,rotation:0,steering:0,contact:false}));
      if (managed) this.resetState(spawn);
      else this.reset(spawn);
    } catch (error) {
      this.dispose();
      throw error;
    }
  }
  setTuning(tuning){
    this.#assertActive();
    Object.assign(this.tuning,tuning);
    this.dynamics.configure(this);
  }
  resetState(p){
    this.#assertActive();
    const yaw=p.yaw||0;this.chassis.setTranslation({x:p.x,y:(p.y??.16)+this.geometry.originHeight+.06,z:p.z},true);this.chassis.setRotation({x:0,y:Math.sin(yaw/2),z:0,w:Math.cos(yaw/2)},true);this.chassis.setLinvel({x:0,y:0,z:0},true);this.chassis.setAngvel({x:0,y:0,z:0},true);this.chassis.resetForces(true);this.chassis.resetTorques(true);
    this.steer=0;this.steeringInput=0;this.handbrakeBlend=0;this.shake=0;this.impactCooldown=0;this.distance=0;this.verticalAcceleration=0;this.skid=0;
    this.dynamics.reset();
    for(const tyre of this.tyres)tyre.setSensor(false);
    for(let i=0;i<4;i++){this.controller.setWheelEngineForce(i,0);this.controller.setWheelBrake(i,0);this.controller.setWheelSteering(i,0);}
    this.audioAvailableForce=this.audioDriveForce=0;
    this.readState();
  }
  reset(p){
    this.#assertActive();
    if (!this.events) throw new Error('Reset managed vehicles through SimulationWorld.');
    this.resetState(p);
    // Settle the suspension before handing control back; this does not consume trip time.
    for(let i=0;i<100;i++)this.integrate(PHYSICS_TICK_SECONDS,{},true);
    this.shake=0;this.impactCooldown=0;this.distance=0;this.readState();
  }
  stop(){this.#assertActive();const v=this.chassis.linvel();this.chassis.setLinvel({x:0,y:v.y,z:0},true);}
  setVelocity(v){this.#assertActive();this.chassis.setLinvel(v,true);this.readState();}
  steeringLimit(){return this.steeringAngle(1);}
  steeringAngle(input){
    // Keep parking lock, with a sportier usable range at speed. Input response
    // is handled separately so the speed limit cannot create a dead zone.
    const speed=Math.hypot(this.speed,this.sideSpeed);
    const speedReduction=this.tuning.steeringSpeedReduction??1;
    const parkingLock=.56;
    const baseLimit=Math.min(parkingLock,Math.atan(this.geometry.wheelbase*16/(speed*speed*speedReduction+24)));
    const highSpeedSteering=this.tuning.highSpeedSteering??1;
    const {start,full}=HIGH_SPEED_STEERING_KPH;
    const progress=clamp((speed*3.6-start)/(full-start),0,1);
    const blend=progress*progress*(3-2*progress);
    const highwayScale=1+(highSpeedSteering-1)*blend;
    const requested=input*Math.min(parkingLock,baseLimit*highwayScale)*this.tuning.steering;
    return this.dynamics.limitCornerSteering?.(requested,speed,highwayScale)??requested;
  }
  wheelSteering(index){
    const {wheels,wheelbase}=this.geometry;
    const wheel=wheels[index];if(!wheel.front||Math.abs(this.steer)<1e-6)return 0;
    // Ackermann geometry keeps the inside and outside tyres on their own arcs.
    return Math.atan(wheelbase/(wheelbase/Math.tan(this.steer)+wheel.x));
  }
  readState(){
    this.#assertActive();
    const p=this.chassis.translation(),q=this.chassis.rotation(),forward=rotate({x:0,y:0,z:-1},q),up=rotate({x:0,y:1,z:0},q),vel=this.chassis.linvel();
    const right=rotate({x:1,y:0,z:0},q);
    this.x=p.x;this.y=p.y;this.z=p.z;this.rotation={...q};this.yaw=Math.atan2(-forward.x,-forward.z);this.pitch=Math.asin(clamp(forward.y,-1,1));this.roll=Math.atan2(right.y,up.y);this.upY=up.y;this.speed=vel.x*forward.x+vel.y*forward.y+vel.z*forward.z;this.velocity={...vel};this.grounded=0;this.sideSpeed=dot(vel,right);
    for(let i=0;i<4;i++){
      const {contact,length,rotation}=this.dynamics.wheels[i];
      this.wheelState[i]={contact,length,rotation,steering:this.controller.wheelSteering(i)??0};
      if(contact)this.grounded++;
    }
  }
  prepareStep(dt,input){
    this.dynamics.constrainAttitude?.(this);
    this.readState();const oldVelocity=this.velocity,oldSpeed=this.speed;
    const speed=Math.hypot(this.speed,this.sideSpeed),assist=1/(1+(speed/14)**2),turn=clamp(input.turn||0,-1,1);
    // One keyboard filter: immediate, progressive response without a second
    // rack delay. Releasing or reversing direction centres the wheel faster.
    // The smaller lock at speed already slows the actual wheel rotation.
    const inputRate=!turn||turn*this.steeringInput<0?6:3.2-.8*assist;
    this.steeringInput+=clamp(turn-this.steeringInput,-inputRate*dt,inputRate*dt);
    this.steer=this.steeringAngle(Math.sign(this.steeringInput)*Math.abs(this.steeringInput)**1.2);
    this.handbrakeBlend+=((input.handbrake?1:0)-this.handbrakeBlend)*(1-Math.exp(-dt*(input.handbrake?18:16)));
    const equivalentSpeed=this.speed;
    const direction=this.dynamics.selectDriveDirection?.(this.speed,this.sideSpeed,input)
      ?? (this.speed<-.6?-1:this.speed>.6?1:0);
    let drive=0,braking=false;
    if(input.gas){if(direction<0)braking=true;else drive=5300/(1+equivalentSpeed*equivalentSpeed/1250);}
    if(input.brake){if(direction>0)braking=true;else drive=-3900*clamp(1+equivalentSpeed/13.5,0,1);}
    if(input.gas&&input.brake)braking=true;
    // The opposite-direction control brakes first, including when the player
    // still holds the accelerator. Engine force must not fight the brakes.
    if(braking)drive=0;
    drive=this.dynamics.engineForce
      ?this.dynamics.engineForce(drive,this.tuning,equivalentSpeed,input.gear,dt)
      :drive*this.tuning.drive;
    if(this.dynamics.limitDriveForce)drive=this.dynamics.limitDriveForce(drive,equivalentSpeed,dt,this.velocity);
    // Audio reads the same available and transmitted effort as the wheels.
    this.audioAvailableForce=Math.abs(drive);
    drive*=Number.isFinite(input.driveScale)?clamp(input.driveScale,0,this.tuning.engineMode==='rated'?1:1.10):1;
    this.audioDriveForce=Math.abs(drive);
    this.chassis.resetForces(true);this.chassis.resetTorques(true);
    return {oldVelocity,oldSpeed,drive,braking,handbrake:input.handbrake};
  }
  finishStep(dt,{oldVelocity,oldSpeed},collision,settling=false){
    this.dynamics.limitGroundSpeed?.(this.chassis);
    this.dynamics.constrainAttitude?.(this);
    this.readState();
    this.verticalAcceleration=(this.velocity.y-oldVelocity.y)/dt;
    // A bump is a measured vertical chassis impulse, including landings and curbs.
    const severity=Math.max(0,this.verticalAcceleration-13)*.065;
    this.impactCooldown=Math.max(0,this.impactCooldown-dt);let impact=0;
    if(!settling&&severity>1.5&&this.impactCooldown===0){impact=severity;this.shake=Math.max(this.shake,clamp(severity*.11,.03,.85));this.impactCooldown=.35;}
    this.shake=Math.max(this.shake,Math.min(.8,collision*.15))*Math.exp(-dt*5);
    return {impact,collision,acceleration:(this.speed-oldSpeed)/dt};
  }
  integrate(dt,input,settling=false){
    this.#assertActive();
    if (!this.events) throw new Error('Step managed vehicles through SimulationWorld.');
    const prepared=this.prepareStep(dt,input);
    this.dynamics.applyForces(this,dt,prepared.drive,prepared.braking,prepared.handbrake);
    this.world.timestep=dt;this.world.step(this.events);let collision=0;
    const mass=this.chassis.mass();
    this.events.drainContactForceEvents(e=>{const f=e.totalForce();const horizontalImpulse=Math.hypot(f.x,f.z)*dt/mass;collision=Math.max(collision,horizontalImpulse);});
    return this.finishStep(dt,prepared,collision,settling);
  }
  step(dt,input={}){
    this.#assertActive();
    if (!Number.isFinite(dt) || dt <= 0 || dt > 5) throw new RangeError('dt must be greater than 0 and at most 5 seconds.');
    const previous={x:this.x,z:this.z},count=Math.max(1,Math.ceil(dt/PHYSICS_TICK_SECONDS)),h=dt/count;let impact=0,collision=0,acceleration=0;
    for(let i=0;i<count;i++){const event=this.integrate(h,input);impact=Math.max(impact,event.impact);collision=Math.max(collision,event.collision);acceleration=event.acceleration;}
    this.distance+=Math.hypot(this.x-previous.x,this.z-previous.z);return {previous,impact,collision,acceleration};
  }
  dispose(){
    if (this.#disposed) return;
    if (this.controller) this.world.removeVehicleController(this.controller);
    this.world.removeRigidBody(this.chassis);
    this.events?.free();
    this.#disposed = true;
  }
}
