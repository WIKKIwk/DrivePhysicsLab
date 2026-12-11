import { ARCH_STEP_RAD } from './arch-clearance.mjs';

export const WHEEL_ORDER = Object.freeze(['FL', 'FR', 'RL', 'RR']);
export const GEOMETRY_VERSION = 1;
// Legacy reference data. createVehicleGeometry resolves physical dimensions
// and produces the separate, versioned geometry used by managed actors.
export const CAR = { mass: 1250, wheelbase: 2.74, steeringRatio: 16, originHeight: .60, radius: .316, restLength: .372, wheels: [
  { x: -.772, z: -1.483, front: true }, { x: .761, z: -1.470, front: true },
  { x: -.772, z: 1.263, front: false }, { x: .761, z: 1.259, front: false },
] };
export const REFERENCE_FRONT_AREA_M2 = 2.25;
export const REFERENCE_SIDE_AREA_M2 = 5.8;

const unitScale = { x: 1, y: 1, z: 1 };
const sectionsByHull = [
  [[-2.31, -.17, .70, .10, .65], [-1.49, -.28, .83, .20, .81],
    [1.34, -.28, .83, .23, .80], [2.31, -.16, .70, .20, .65]],
  [[-1.22, .14, .73, .26, .63], [-.48, .14, .78, .85, .57],
    [.63, .15, .78, .85, .55], [1.40, .16, .74, .36, .62]],
];

export function referenceChassisColliders({ bodyScale = unitScale, originHeight }) {
  return sectionsByHull.map(sections => ({
    type: 'roundedConvexHull', radiusM: .02,
    pointsM: sections.flatMap(([z, bottom, lowerHalfWidth, top, upperHalfWidth]) => {
      const depth = z * bodyScale.z;
      const low = (bottom + CAR.originHeight) * bodyScale.y - originHeight;
      const high = (top + CAR.originHeight) * bodyScale.y - originHeight;
      const lower = lowerHalfWidth * bodyScale.x, upper = upperHalfWidth * bodyScale.x;
      return [-lower, low, depth, lower, low, depth, -upper, high, depth, upper, high, depth];
    }),
  }));
}

function number(value, path, min = -Infinity, inclusive = true) {
  if (!Number.isFinite(value) || !Number.isFinite(Math.fround(value)) || (inclusive ? value < min : value <= min)) {
    throw new TypeError(`${path} must be finite${min === -Infinity ? '' : ` and ${inclusive ? 'at least' : 'greater than'} ${min}`}.`);
  }
  return value === 0 ? 0 : value;
}

function hasHullVolume(points) {
  const vectors = [];
  for (let i = 3; i < points.length; i += 3) {
    vectors.push([0, 1, 2].map(j => Math.fround(points[i + j]) - Math.fround(points[j])));
  }
  const direction = vectors.find(v => v.some(Boolean));
  if (!direction) return false;
  const [x, y, z] = direction;
  const normal = vectors.map(([a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a]).find(v => v.some(Boolean));
  return Boolean(normal && vectors.some(v => v.reduce((dot, value, j) => dot + value * normal[j], 0) !== 0));
}

function checkVersionedFields(source, resolved, path) {
  if (typeof resolved !== 'object') {
    if (typeof source !== typeof resolved) throw new TypeError(`${path} must be a ${typeof resolved}.`);
    return;
  }
  if (!source || typeof source !== 'object' || Array.isArray(source) !== Array.isArray(resolved)) {
    throw new TypeError(`${path} does not match the versioned geometry.`);
  }
  for (const key of Object.keys(source)) {
    if (!Object.hasOwn(resolved, key)) throw new TypeError(`${path}.${key} is not a versioned geometry field.`);
  }
  for (const [key, value] of Object.entries(resolved)) checkVersionedFields(source[key], value, `${path}.${key}`);
}

/** Return a JSON-safe SI geometry in chassis-local +Y up, -Z forward axes. */
export function createVehicleGeometry(source = CAR) {
  if (!source || typeof source !== 'object' || Array.isArray(source)) throw new TypeError('Vehicle geometry must be an object.');
  if (source.schemaVersion !== undefined && source.schemaVersion !== GEOMETRY_VERSION) {
    throw new RangeError(`Unsupported vehicle geometry version: ${source.schemaVersion}`);
  }
  const wheelbase = number(source.wheelbase, 'wheelbase', 0, false);
  const radius = number(source.radius, 'radius', 0, false);
  const restLength = number(source.restLength, 'restLength', 0, false);
  const originHeight = number(source.originHeight, 'originHeight', 0);
  const bodyScale = Object.fromEntries(['x', 'y', 'z'].map(axis => [axis,
    number((source.bodyScale === undefined ? unitScale : source.bodyScale)?.[axis], `bodyScale.${axis}`, 0, false)]));
  if (!Array.isArray(source.wheels) || source.wheels.length !== WHEEL_ORDER.length) {
    throw new TypeError('Vehicle geometry needs four wheels in FL, FR, RL, RR order.');
  }
  const wheels = WHEEL_ORDER.map((id, i) => {
    const wheel = source.wheels[i], front = i < 2;
    if (!wheel || (wheel.id !== undefined && wheel.id !== id) || (wheel.front !== undefined && wheel.front !== front)) {
      throw new TypeError(`wheels[${i}] must describe the ${id} wheel.`);
    }
    const corner = { id, front, x: number(wheel.x, `${id}.x`), y: number(wheel.y ?? 0, `${id}.y`),
      z: number(wheel.z, `${id}.z`), radius: number(wheel.radius ?? radius, `${id}.radius`, 0, false),
      width: number(wheel.width ?? .07 / .27, `${id}.width`, 0, false) };
    if (wheel.archLengths === undefined && wheel.archSteering === undefined && wheel.archAngleStep === undefined) return corner;
    if (!Array.isArray(wheel.archLengths) || !wheel.archLengths.length || wheel.archLengths.length % 2 === 0) {
      throw new TypeError(`${id}.archLengths needs an odd number of samples centered at zero.`);
    }
    if (wheel.archLengths.length > 361) throw new RangeError(`${id}.archLengths is limited to 361 samples.`);
    const archAngleStep = number(wheel.archAngleStep ?? ARCH_STEP_RAD, `${id}.archAngleStep`, 0, false);
    const archLengths = Array.from(wheel.archLengths, (value, j) => number(value, `${id}.archLengths[${j}]`, 0));
    const extent = ((archLengths.length - 1) / 2) * archAngleStep;
    const bounds = wheel.archSteering ?? [-extent, extent];
    if (!Array.isArray(bounds) || bounds.length !== 2 || !Number.isFinite(bounds[0]) || !Number.isFinite(bounds[1]) ||
        bounds[0] < -extent || bounds[0] > 0 || bounds[1] < 0 || bounds[1] > extent) {
      throw new TypeError(`${id}.archSteering must bracket zero within the arch table.`);
    }
    return { ...corner, archAngleStep, archLengths, archSteering: bounds.map(value => value === 0 ? 0 : value) };
  });
  const [fl, fr, rl, rr] = wheels;
  if (!(fl.x < fr.x && rl.x < rr.x && fl.z + fr.z < rl.z + rr.z)) {
    throw new RangeError('Wheel hardpoints must have left wheels at lower X and the front axle at lower Z.');
  }
  const descriptions = source.chassisColliders ?? referenceChassisColliders({ bodyScale, originHeight });
  if (!Array.isArray(descriptions) || !descriptions.length) throw new TypeError('Vehicle geometry needs a chassis collider.');
  if (descriptions.length > 16) throw new RangeError('chassisColliders is limited to 16 hulls.');
  const chassisColliders = Array.from(descriptions, (shape, i) => {
    const path = `chassisColliders[${i}]`;
    if (shape?.type !== 'roundedConvexHull' || !Array.isArray(shape.pointsM) || shape.pointsM.length < 12 || shape.pointsM.length % 3) {
      throw new TypeError(`${path} must be a rounded convex hull with at least four XYZ points.`);
    }
    if (shape.pointsM.length > 768) throw new RangeError(`${path} is limited to 256 points.`);
    const pointsM = Array.from(shape.pointsM, (value, j) => number(value, `${path}.pointsM[${j}]`));
    if (!hasHullVolume(pointsM)) throw new RangeError(`${path} points must span a volume.`);
    return { type: shape.type, radiusM: number(shape.radiusM, `${path}.radiusM`, 0), pointsM };
  });
  const geometry = { schemaVersion: GEOMETRY_VERSION, wheelbase, originHeight, radius, restLength,
    steeringRatio: number(source.steeringRatio ?? CAR.steeringRatio, 'steeringRatio', 0, false),
    frontArea: number(source.frontArea ?? REFERENCE_FRONT_AREA_M2, 'frontArea', 0),
    sideArea: number(source.sideArea ?? REFERENCE_SIDE_AREA_M2, 'sideArea', 0), bodyScale, wheels, chassisColliders };
  if (source.schemaVersion !== undefined) checkVersionedFields(source, geometry, 'geometry');
  return geometry;
}
