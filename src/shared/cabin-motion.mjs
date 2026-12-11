import * as THREE from '../../vendor/build/three.module.js';
import { DrivetrainControl } from './drivetrain-control.mjs';

const clamp=THREE.MathUtils.clamp;
const axes=['pitch','roll','yaw','x','y','z'];
const smooth=t=>{t=clamp(t,0,1);return t*t*(3-2*t);};
export const gearLabel=gear=>gear<0?'R':gear===0?'N':String(gear);
const gate={
  '-1':{x:.060,z:.038},0:{x:0,z:0},
  1:{x:-.034,z:-.034},2:{x:-.034,z:.034},
  3:{x:0,z:-.034},4:{x:0,z:.034},
  5:{x:.034,z:-.034},6:{x:.034,z:.034},
};
class Spring {
  constructor(frequency,damping){this.frequency=frequency;this.damping=damping;this.reset();}
  reset(){this.value=0;this.velocity=0;}
  step(dt,target,limit){
    // Exact damped-spring integration gives the same motion at different render
    // rates and stays stable if a frame takes longer during asset loading.
    const w=this.frequency,z=this.damping,wd=w*Math.sqrt(1-z*z),decay=Math.exp(-z*w*dt);
    const offset=this.value-target,velocity=this.velocity,c=Math.cos(wd*dt),s=Math.sin(wd*dt)/wd;
    this.value=target+decay*(offset*c+(velocity+z*w*offset)*s);
    this.velocity=decay*(velocity*c-(z*w*velocity+w*w*offset)*s);
    if(Math.abs(this.value)>limit){this.value=clamp(this.value,-limit,limit);if(this.value*this.velocity>0)this.velocity=0;}
    return this.value;
  }
}

// Inertial motion is driven by world velocity changes, then expressed in the
// car's frame. Turning at constant speed therefore still produces lateral load.
export class CabinMotion {
  constructor(){
    this.previous=new THREE.Vector3();this.delta=new THREE.Vector3();this.inverse=new THREE.Quaternion();
    this.previousRotation=new THREE.Quaternion();this.currentRotation=new THREE.Quaternion();this.rotationDelta=new THREE.Quaternion();
    this.springs={};
    for(const [name,w,damping] of [['camera',14.5,.89],['driver',10,.66],['passenger',7.4,.48],['driverBody',8.2,.87],['passengerBody',5.3,.63]]){
      this.springs[name]=Object.fromEntries(axes.map(axis=>[axis,new Spring(w,damping)]));
      this[name]={pitch:0,roll:0,yaw:0,x:0,y:0,z:0};
    }
    this.crashSprings={};
    for(const [name,w,damping]of [['camera',12,.30],['driver',11,.26],['passenger',9,.24],['driverBody',10,.40],['passengerBody',8,.36]])this.crashSprings[name]=Object.fromEntries(axes.map(axis=>[axis,new Spring(w,damping)]));
    this.crash={active:false,strength:0,cooldown:0};this.localImpulse=new THREE.Vector3();
    this.acceleration={forward:0,lateral:0,vertical:0};this.angularVelocity={pitch:0,roll:0,yaw:0};this.longitudinalJerk=0;
    this.seatSprings={driver:new Spring(11,.76),passenger:new Spring(7.2,.58)};
    this.airtime={load:1,amount:0,seconds:0,driverLift:0,passengerLift:0};
    this.drivetrain=new DrivetrainControl();this.updateShiftPose(this.drivetrain.shift);
    this.pedals={gas:0,brake:0};this.time=0;this.phase=0;this.activity=0;this.speedFov=0;
    this.previousSuspension=0;this.suspensionRate=0;this.initialized=false;
  }
  suspension(vehicle){
    const wheels=vehicle.wheelState?.filter(w=>w.contact&&Number.isFinite(w.length));
    return wheels?.length?wheels.reduce((sum,w)=>sum+w.length,0)/wheels.length:this.previousSuspension;
  }
  reset(vehicle){
    this.previous.copy(vehicle.velocity);this.previousRotation.copy(vehicle.rotation);this.initialized=true;
    for(const name of Object.keys(this.springs))for(const axis of axes){this.springs[name][axis].reset();this[name][axis]=0;}
    for(const springs of Object.values(this.crashSprings))for(const spring of Object.values(springs))spring.reset();
    this.crash={active:false,strength:0,cooldown:0};this.localImpulse.set(0,0,0);
    this.acceleration={forward:0,lateral:0,vertical:0};this.angularVelocity={pitch:0,roll:0,yaw:0};this.longitudinalJerk=0;
    for(const spring of Object.values(this.seatSprings))spring.reset();
    this.airtime={load:1,amount:0,seconds:0,driverLift:0,passengerLift:0};
    this.drivetrain.reset(vehicle);this.updateShiftPose(this.drivetrain.shift);this.pedals={gas:0,brake:0};
    this.time=0;this.phase=0;this.activity=0;this.speedFov=0;
    this.previousSuspension=this.suspension(vehicle);this.suspensionRate=0;
  }
  stepAirtime(dt,vehicle){
    // Proper acceleration is the load felt in the seat: 1 g at rest and
    // approximately 0 g in free fall, including an airborne, tilted chassis.
    const q=this.currentRotation,upY=1-2*(q.x*q.x+q.z*q.z),state=this.airtime;
    const load=clamp(this.delta.y/9.81+upY,0,5);
    state.load+=(load-state.load)*(1-Math.exp(-dt*22));
    state.amount=smooth((.78-state.load)/.68)*smooth((upY-.3)/.4);
    state.seconds=vehicle.grounded?0:state.seconds+dt;
    for(const [role,height,limit]of [['driver',.032,.040],['passenger',.058,.075]]){
      const spring=this.seatSprings[role],lift=spring.step(dt,state.amount*height,limit);
      // The cushion stops the downward return; rebound can lift the occupant
      // again, but the pelvis must never travel inside the seat.
      if(lift<0){spring.value=0;spring.velocity=Math.max(0,spring.velocity);}
      state[role+'Lift']=Math.max(0,spring.value);
    }
  }
  stepGears(dt,vehicle,input){
    this.drivetrain.step(dt,vehicle,input);
    this.updateShiftPose(this.drivetrain.shift);
  }
  updateShiftPose(shift){
    this.shift=shift;
    const {phase}=shift;
    // Reach first, move through the H-gate while holding the knob, then return.
    shift.amount=phase<.26?smooth(phase/.26):phase<.70?1:1-smooth((phase-.70)/.30);
    const from=gate[shift.fromGear],to=gate[shift.toGear];
    if(phase<.26){shift.leverX=from.x;shift.leverZ=from.z;}
    else if(phase<.40){shift.leverX=from.x;shift.leverZ=from.z*(1-smooth((phase-.26)/.14));}
    else if(phase<.52){shift.leverX=THREE.MathUtils.lerp(from.x,to.x,smooth((phase-.40)/.12));shift.leverZ=0;}
    else{shift.leverX=to.x;shift.leverZ=to.z*smooth((phase-.52)/.14);}
  }
  stepCrash(dt,event){
    this.crash.cooldown=Math.max(0,this.crash.cooldown-dt);
    const severity=Math.max(event.collision||0,Math.hypot(this.localImpulse.x,this.localImpulse.z));
    const hit=event.collision>1.6&&severity>2&&this.crash.cooldown===0;
    if(hit){
      const strength=clamp(severity/12,.25,1),forward=this.localImpulse.z>=0?-1:1,lateral=clamp(-this.localImpulse.x/Math.max(1,severity),-1,1);
      for(const [name,springs]of Object.entries(this.crashSprings)){
        const camera=name==='camera',body=name.endsWith('Body'),passenger=name.startsWith('passenger');
        const kick={pitch:forward*(camera?.40:body?.18:passenger?.76:.66),roll:lateral*(camera?.13:body?.08:.20),yaw:lateral*.065,x:lateral*(camera?.10:body?.018:.025),y:-(camera?.07:body?.008:.018),z:forward*(camera?.30:body?.045:passenger?.12:.10)};
        for(const axis of axes)springs[axis].velocity+=kick[axis]*springs[axis].frequency*strength;
      }
      this.crash.cooldown=.35;
    }
    this.crash.strength=0;
    for(const [name,springs]of Object.entries(this.crashSprings)){
      const camera=name==='camera',body=name.endsWith('Body');
      const limits={pitch:camera?.35:body?.16:.65,roll:camera?.13:body?.08:.20,yaw:.07,x:camera?.10:body?.018:.025,y:camera?.07:body?.008:.018,z:camera?.24:body?.045:.10};
      for(const axis of axes){
        const value=springs[axis].step(dt,0,limits[axis]);this[name][axis]+=value;
        this.crash.strength=Math.max(this.crash.strength,Math.abs(value));
      }
    }
    this.crash.active=this.crash.strength>.001;
  }
  step(dt,vehicle,input={},event={}){
    if(!this.initialized){this.reset(vehicle);return;}
    if(!Number.isFinite(dt)||dt<=0)return;
    this.time+=dt;
    this.delta.copy(vehicle.velocity).sub(this.previous).divideScalar(dt);
    this.previous.copy(vehicle.velocity);this.currentRotation.copy(vehicle.rotation);this.inverse.copy(this.currentRotation).invert();this.delta.applyQuaternion(this.inverse);
    this.localImpulse.copy(this.delta).multiplyScalar(dt);
    this.stepAirtime(dt,vehicle);
    const measured={forward:clamp(-this.delta.z,-15,15),lateral:clamp(this.delta.x,-15,15),vertical:vehicle.grounded?clamp(this.delta.y,-24,24):0};
    const blend=1-Math.exp(-dt*14);
    const previousForward=this.acceleration.forward;
    for(const key of Object.keys(measured))this.acceleration[key]+=(measured[key]-this.acceleration[key])*blend;
    const {forward,lateral,vertical}=this.acceleration;
    this.longitudinalJerk=clamp((forward-previousForward)/dt,-35,35);
    const jerk=this.longitudinalJerk;
    const speed=Math.abs(vehicle.speed??new THREE.Vector3().copy(vehicle.velocity).length()),grounded=!!vehicle.grounded;
    this.activity+=(smooth((speed-.2)/4)-this.activity)*(1-Math.exp(-dt*7));
    this.phase+=dt*speed*2.4;
    const moving=this.activity*(grounded?1:0),impact=Math.max(Math.abs(vertical)/10,vehicle.shake||0);

    // Lag behind chassis rotation as well as translation. This keeps the head
    // from feeling welded to the car while the real suspension pitches/rolls.
    this.rotationDelta.copy(this.previousRotation).invert().multiply(this.currentRotation).normalize();
    this.previousRotation.copy(this.currentRotation);
    if(this.rotationDelta.w<0)this.rotationDelta.set(-this.rotationDelta.x,-this.rotationDelta.y,-this.rotationDelta.z,-this.rotationDelta.w);
    const half=Math.acos(clamp(this.rotationDelta.w,-1,1)),factor=half>1e-6?2*half/(Math.sin(half)*dt):2/dt;
    for(const [key,axis] of [['pitch','x'],['roll','z'],['yaw','y']]){
      const value=clamp(this.rotationDelta[axis]*factor,-3.5,3.5)*Math.max(this.activity,clamp(impact,0,1));
      this.angularVelocity[key]+=(value-this.angularVelocity[key])*(1-Math.exp(-dt*18));
    }
    const suspension=this.suspension(vehicle),rate=grounded?clamp((suspension-this.previousSuspension)/dt,-1.5,1.5):0;
    // Slow kerbs and landings still move the head even without cruising speed.
    this.previousSuspension=suspension;this.suspensionRate+=(rate-this.suspensionRate)*(1-Math.exp(-dt*16));

    // W/S also brake against the current direction and accelerate in reverse.
    // Animate the physical pedal used, rather than the name of the control.
    const signedSpeed=vehicle.speed||0;
    const direction=vehicle.dynamics?.driveDirection ?? (signedSpeed<-.6?-1:signedSpeed>.6?1:0);
    const braking=Boolean(input.gas&&input.brake||input.gas&&direction<0||input.brake&&direction>0);
    const powering=Boolean(input.gas&&direction>=0||input.brake&&direction<=0);
    const pedalTargets={gas:powering&&!braking?1:0,brake:braking?1:0};
    for(const key of ['gas','brake'])this.pedals[key]+=(pedalTargets[key]-this.pedals[key])*(1-Math.exp(-dt*12));
    this.stepGears(dt,vehicle,input);
    const shifting=this.shift.amount,engagement=this.shift.engagement,{pitch:angularPitch,roll:angularRoll,yaw:angularYaw}=this.angularVelocity;
    const texture=moving*smooth(speed/12),bob=Math.sin(this.phase)*.0045*texture+Math.sin(this.phase*1.87)*.0018*texture;
    this.speedFov+=(clamp((speed-5)*.19,0,6)-this.speedFov)*(1-Math.exp(-dt*2.5));
    const steer=(vehicle.steer||0)*this.activity;

    for(const name of Object.keys(this.springs)){
      const camera=name==='camera',body=name.endsWith('Body'),passenger=name.startsWith('passenger');
      const limits=camera?{pitch:.15,roll:.07,yaw:.09,x:.075,y:.05+this.airtime.driverLift,z:.13}:body?{pitch:passenger?.18:.13,roll:passenger?.20:.145,yaw:.045,x:passenger?.045:.028,y:.018,z:passenger?.035:.024}:{pitch:passenger?.29:.23,roll:passenger?.30:.24,yaw:.12,x:.022,y:.038,z:.024};
      let target;
      if(camera)target={
        pitch:forward*.018+jerk*.0010-angularPitch*.045-vertical*.006-shifting*.027+engagement*.014+bob*.6,
        roll:lateral*.0045-angularRoll*.035,
        yaw:steer*.12+angularYaw*.04-shifting*.025,
        x:-lateral*.007+shifting*.008,
        y:-vertical*.014-this.suspensionRate*.0045+bob+this.airtime.driverLift,
        z:forward*.024+jerk*.0007-shifting*.014,
      };
      else if(body)target={
        pitch:forward*(passenger?.024:.018)+jerk*(passenger?.0012:.0009)-angularPitch*.025+(passenger?engagement*.012:-shifting*.025),
        roll:lateral*(passenger?.017:.011)-angularRoll*.025-(passenger?0:shifting*.040),
        yaw:passenger?steer*.035:-shifting*.040,
        x:-lateral*(passenger?.0047:.003)+(passenger?0:shifting*.016),
        y:-vertical*.0011+bob*(passenger?.8:.5),
        z:forward*(passenger?.006:.004)+jerk*.00025-(passenger?0:shifting*.009),
      };
      else target={
        pitch:forward*(passenger?.039:.032)+jerk*(passenger?.0022:.0016)-angularPitch*(passenger?.055:.04)+(passenger?engagement*.020:-shifting*.035),
        roll:lateral*(passenger?.030:.022)-angularRoll*.035,
        yaw:steer*(passenger?.13:.16)-(passenger?0:shifting*.10),
        x:-lateral*(passenger?.002:.0013),
        y:-vertical*(passenger?.0025:.002)+bob*(passenger?1.4:1),
        z:forward*(passenger?.002:.0013)+jerk*.00016,
      };
      for(const axis of axes)this[name][axis]=this.springs[name][axis].step(dt,clamp(target[axis],-limits[axis],limits[axis]),limits[axis]);
    }
    this.stepCrash(dt,event);
  }
}
