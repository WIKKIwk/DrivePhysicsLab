import { WHEEL_ORDER } from '../shared/vehicle-geometry.mjs';

const units = Object.freeze({
  vehicles: Object.freeze({ tick: 'tick', timeS: 's', actorId: 'id', xM: 'm', yM: 'm', zM: 'm',
    speedMps: 'm/s', sideSpeedMps: 'm/s', accelerationMps2: 'm/s²', distanceM: 'm',
    yawRad: 'rad', pitchRad: 'rad', rollRad: 'rad', steerRad: 'rad', contacts: 'count', gear: 'index' }),
  wheels: Object.freeze({ tick: 'tick', timeS: 's', actorId: 'id', wheelId: 'id', contact: 'boolean',
    lengthM: 'm', steeringRad: 'rad', angularSpeedRadS: 'rad/s', loadN: 'N', damperForceN: 'N',
    longitudinalForceN: 'N', lateralForceN: 'N', slipRatio: '1', slipAngleRad: 'rad' }),
});

export function createTelemetryRecorder() {
  const result = { schemaVersion: 1, units, vehicles: [], wheels: [] };
  return { result, record(frame) {
    for (const vehicle of frame.vehicles) {
      const common = { tick: frame.tick, timeS: frame.time, actorId: vehicle.id };
      result.vehicles.push({ ...common, xM: vehicle.x, yM: vehicle.y, zM: vehicle.z,
        speedMps: vehicle.speed, sideSpeedMps: vehicle.sideSpeed, accelerationMps2: vehicle.event.acceleration,
        distanceM: vehicle.distance, yawRad: vehicle.yaw, pitchRad: vehicle.pitch, rollRad: vehicle.roll,
        steerRad: vehicle.steer, contacts: vehicle.grounded, gear: vehicle.gear });
      vehicle.wheelState.forEach((wheel, i) => result.wheels.push({ ...common, wheelId: WHEEL_ORDER[i], contact: wheel.contact,
        lengthM: wheel.length, steeringRad: wheel.steering, angularSpeedRadS: wheel.omega,
        loadN: wheel.load, damperForceN: wheel.damperForce, longitudinalForceN: wheel.longitudinalForce,
        lateralForceN: wheel.lateralForce, slipRatio: wheel.slipRatio, slipAngleRad: wheel.slipAngle }));
    }
  } };
}

function csvValue(value) {
  if (value === null) return '';
  const text = String(value);
  return /[",\r\n]/.test(text) ? `"${text.replaceAll('"', '""')}"` : text;
}

function columnsFor(telemetry, table) {
  if (!Object.hasOwn(units, table)) throw new RangeError(`Unknown telemetry table: ${table}`);
  return Object.keys(telemetry.units[table]);
}

function csvRow(columns, row) {
  return columns.map(key => csvValue(row[key])).join(',');
}

export function telemetryCsvRows(telemetry, table) {
  const columns = columnsFor(telemetry, table);
  return telemetry[table].map(row => csvRow(columns, row) + '\n').join('');
}

/** Write the same columns as JSON. Column units are in JSON and the manifest. */
export function telemetryCsv(telemetry, table) {
  const columns = columnsFor(telemetry, table);
  return [columns.join(','), ...telemetry[table].map(row => csvRow(columns, row))].join('\n') + '\n';
}
