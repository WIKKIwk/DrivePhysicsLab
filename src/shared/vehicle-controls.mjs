import { LAB_VEHICLE_DEFAULTS, LAB_MASS_KG, MAX_SPEED_LIMIT_KPH } from '../lab/lab-vehicle-dynamics.mjs';
import { LAB_DAMPERS } from '../lab/lab-dampers.mjs';
import { LAB_ROADS } from '../lab/lab-tires.mjs';

export const isFiniteF32 = value => Number.isFinite(value) && Number.isFinite(Math.fround(value));

function checkObject(value, path) {
  if (!value || typeof value !== 'object' || ![null, Object.prototype].includes(Object.getPrototypeOf(value))) {
    throw new TypeError(`${path} must be a plain object.`);
  }
}

const tuningFields = Object.keys(LAB_VEHICLE_DEFAULTS);
const tuningChoices = {
  engineMode: ['rated', 'displacement'], drivetrain: ['fwd', 'rwd', 'awd'],
  roadCondition: Object.keys(LAB_ROADS), damperProfile: Object.keys(LAB_DAMPERS),
};
const nonnegative = new Set(['dragCoefficient', 'windSpeed', 'drive', 'brake', 'steering', 'steeringSpeedReduction',
  'highSpeedSteering', 'frontAntiRoll', 'rearAntiRoll', 'compression', 'rebound', 'peakTorqueNm', 'peakPowerPs']);
const positive = new Set(['centerHeight', 'frontSpring', 'rearSpring', 'engineLiters', 'grip']);

export function validateVehicleTuning(value, path = 'tuning') {
  checkObject(value, path);
  for (const key of Object.keys(value)) {
    if (!tuningFields.includes(key)) throw new TypeError(`${path}.${key} is not supported.`);
  }
  const normalized = { ...LAB_VEHICLE_DEFAULTS };
  for (const [key, setting] of Object.entries(value)) {
    const name = `${path}.${key}`;
    if (Object.hasOwn(tuningChoices, key)) {
      if (!tuningChoices[key].includes(setting)) throw new RangeError(`${name} is not a supported choice.`);
    } else if (key === 'tractionControl') {
      if (typeof setting !== 'boolean') throw new TypeError(`${name} must be a boolean.`);
    } else {
      if (!isFiniteF32(setting)) throw new TypeError(`${name} must be finite.`);
      if (nonnegative.has(key) && setting < 0 || positive.has(key) && setting <= 0 ||
          key === 'frontWeight' && (setting <= 0 || setting >= 1) ||
          key === 'mass' && (setting < LAB_MASS_KG.min || setting > LAB_MASS_KG.max) ||
          (key === 'rollAssist' || key === 'targetSlip') && (setting < 0 || setting > 1) ||
          (key === 'rearDiffLockPct' || key === 'rearSlideGripPct') && (setting < 0 || setting > 100) ||
          key === 'rearPeakSlipDeg' && (setting <= 0 || setting >= 90)) {
        throw new RangeError(`${name} is outside its supported range.`);
      }
      if (key === 'speedLimitKph' && (!Number.isInteger(setting) || setting < 1 || setting > MAX_SPEED_LIMIT_KPH)) {
        throw new RangeError(`${name} must be an integer in [1, ${MAX_SPEED_LIMIT_KPH}].`);
      }
    }
    normalized[key] = setting;
  }
  return normalized;
}

const inputFields = ['gas', 'brake', 'handbrake', 'turn', 'gear', 'driveScale'];
const neutralInput = Object.freeze({});
export function validateVehicleInput(value = neutralInput, path = 'input') {
  checkObject(value, path);
  for (const key of Object.keys(value)) {
    if (!inputFields.includes(key)) throw new TypeError(`${path}.${key} is not supported.`);
  }
  // Copy only the declared controls. Each value is read once, before any actor advances.
  const input = {};
  for (const key of inputFields) {
    if (!Object.hasOwn(value, key)) continue;
    const control = value[key];
    if (control === undefined) continue;
    if (key === 'turn') {
      if (!isFiniteF32(control) || Math.abs(control) > 1) throw new RangeError(`${path}.turn must be in [-1, 1].`);
    } else if (key === 'gear') {
      if (!Number.isInteger(control) || control < -1 || control > 6) throw new RangeError(`${path}.gear must be an integer in [-1, 6].`);
    } else if (key === 'driveScale') {
      if (!isFiniteF32(control) || control < 0 || control > 1.1) throw new RangeError(`${path}.driveScale must be in [0, 1.1].`);
    } else if (typeof control !== 'boolean') {
      throw new TypeError(`${path}.${key} must be a boolean.`);
    }
    input[key] = control;
  }
  return input;
}
