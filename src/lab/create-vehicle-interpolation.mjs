import { minimumArchLength } from '../shared/arch-clearance.mjs';

export function createVehicleInterpolation(THREE) {
  const { MathUtils, Quaternion, Vector3 } = THREE;
  const { lerp } = MathUtils;
  const cabinAxes = ['x', 'y', 'z', 'pitch', 'yaw', 'roll'];

  function createPose() {
    return {
      x: 0, y: 0, z: 0, rotation: new Quaternion(), yaw: 0, steer: 0, shake: 0, time: 0,
      cabin: { x: 0, y: 0, z: 0, pitch: 0, yaw: 0, roll: 0 },
      wheelState: Array.from({ length: 4 }, () => ({
        length: 0, steering: 0, rotation: 0, spinDelta: 0, omega: 0, contact: false,
        point: new Vector3(), normal: new Vector3(), fx: new Vector3(), fy: new Vector3(),
        hub: new Vector3(), travel: new Vector3(), load: 0,
      })),
    };
  }

  function capture(pose, vehicle, cabin, time, dt, previous) {
    pose.x = vehicle.x;
    pose.y = vehicle.y;
    pose.z = vehicle.z;
    pose.rotation.copy(vehicle.rotation);
    pose.steer = vehicle.steer;
    pose.shake = vehicle.shake;
    pose.time = time;
    for (const axis of cabinAxes) pose.cabin[axis] = cabin[axis];
    for (let i = 0; i < pose.wheelState.length; i++) {
      const out = pose.wheelState[i], wheel = vehicle.wheelState[i], dynamics = vehicle.dynamics.wheels[i];
      out.length = wheel.length;
      out.steering = wheel.steering;
      out.rotation = wheel.rotation;
      out.omega = dynamics.omega;
      // Preserve both direction and whole turns when the solver wraps the wheel angle.
      out.spinDelta = -dynamics.omega * dt;
      out.contact = Boolean(dynamics.contactPoint);
      const anchor = vehicle.geometry.wheels[i];
      out.hub.set(anchor.x, (anchor.y ?? 0) - wheel.length, anchor.z).applyQuaternion(pose.rotation);
      out.hub.x += pose.x;
      out.hub.y += pose.y;
      out.hub.z += pose.z;
      out.load = out.contact ? dynamics.load : 0;
      out.travel.set(0, 0, 0);
      if (dt && out.contact && previous.wheelState[i].contact) {
        // Measure the suspension hub's displacement, including body rotation and suspension travel.
        out.travel.subVectors(out.hub, previous.wheelState[i].hub).multiplyScalar(1 / dt);
      }
      out.fx.set(0, 0, 0);
      out.fy.set(0, 0, 0);
      if (out.contact) {
        out.point.copy(dynamics.contactPoint);
        out.normal.copy(dynamics.contactNormal);
        if (dynamics.contactForward) {
          out.fx.copy(dynamics.contactForward).multiplyScalar(dynamics.longitudinalForce);
          out.fy.crossVectors(dynamics.contactForward, out.normal).multiplyScalar(dynamics.lateralForce);
        }
      }
    }
  }

  class VehicleInterpolation {
    previous = createPose();
    current = createPose();
    pose = createPose();
    up = new Vector3();

    reset(vehicle, cabin, time) {
      this.wheels = vehicle.geometry.wheels;
      capture(this.previous, vehicle, cabin, time, 0);
      capture(this.current, vehicle, cabin, time, 0);
      this.sample(0);
    }

    push(vehicle, cabin, time, dt) {
      const reusable = this.previous;
      this.previous = this.current;
      this.current = reusable;
      capture(this.current, vehicle, cabin, time, dt, this.previous);
    }

    sample(alpha) {
      const { previous: a, current: b, pose } = this;
      pose.x = lerp(a.x, b.x, alpha);
      pose.y = lerp(a.y, b.y, alpha);
      pose.z = lerp(a.z, b.z, alpha);
      const q = pose.rotation.slerpQuaternions(a.rotation, b.rotation, alpha);
      this.up.set(0, 1, 0).applyQuaternion(q);
      pose.yaw = Math.atan2(2 * (q.x * q.z + q.w * q.y), 1 - 2 * (q.x * q.x + q.y * q.y));
      pose.steer = lerp(a.steer, b.steer, alpha);
      pose.shake = lerp(a.shake, b.shake, alpha);
      pose.time = lerp(a.time, b.time, alpha);
      for (const axis of cabinAxes) pose.cabin[axis] = lerp(a.cabin[axis], b.cabin[axis], alpha);
      for (let i = 0; i < pose.wheelState.length; i++) {
        const wheel = pose.wheelState[i], from = a.wheelState[i], to = b.wheelState[i];
        const length = lerp(from.length, to.length, alpha);
        wheel.steering = lerp(from.steering, to.steering, alpha);
        wheel.length = Math.max(length, minimumArchLength(this.wheels[i], wheel.steering));
        wheel.rotation = to.rotation - (1 - alpha) * to.spinDelta;
        wheel.omega = lerp(from.omega, to.omega, alpha);
        wheel.hub.lerpVectors(from.hub, to.hub, alpha);
        wheel.hub.addScaledVector(this.up, length - wheel.length);
        if (from.contact && to.contact) {
          wheel.contact = true;
          wheel.point.lerpVectors(from.point, to.point, alpha);
          wheel.normal.lerpVectors(from.normal, to.normal, alpha).normalize();
          wheel.fx.lerpVectors(from.fx, to.fx, alpha);
          wheel.fy.lerpVectors(from.fy, to.fy, alpha);
          wheel.travel.lerpVectors(from.travel, to.travel, alpha);
          wheel.load = lerp(from.load, to.load, alpha);
        } else {
          const nearest = alpha < .5 ? from : to;
          wheel.contact = nearest.contact;
          wheel.fx.copy(nearest.fx);
          wheel.fy.copy(nearest.fy);
          wheel.travel.copy(nearest.travel);
          wheel.load = nearest.load;
          if (wheel.contact) {
            wheel.point.copy(nearest.point);
            wheel.normal.copy(nearest.normal);
          }
        }
      }
      return pose;
    }
  }

  return VehicleInterpolation;
}
