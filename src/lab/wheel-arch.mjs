import { clamp } from '../shared/core.mjs';
import { ARCH_STEP_RAD as angleStep } from '../shared/arch-clearance.mjs';
export { minimumArchLength } from '../shared/arch-clearance.mjs';

// Match the add-on's five-degree measurements and sample the tyre around its spindle.
const profileBins = 48;
const bumperStroke = .025;

function tyreFootprint(spin, wheel, { Matrix4, Vector3 }) {
  const inverse = new Matrix4().copy(spin.matrixWorld).invert();
  const transform = new Matrix4(), point = new Vector3();
  const halfWidth = wheel.width / 2;
  const step = wheel.width / profileBins;
  const peaks = new Float64Array(profileBins);
  spin.traverseVisible(mesh => {
    if (!mesh.isMesh) return;
    transform.multiplyMatrices(inverse, mesh.matrixWorld);
    const count = mesh.geometry.attributes.position.count;
    for (let i = 0; i < count; i++) {
      mesh.getVertexPosition(i, point).applyMatrix4(transform);
      const bin = clamp(Math.floor((point.x + halfWidth) / step), 0, profileBins - 1);
      peaks[bin] = Math.max(peaks[bin], Math.hypot(point.y, point.z));
    }
  });

  const radius = Math.max(...peaks);
  const pad = .008 + (wheel.front ? Math.hypot(radius, halfWidth) * angleStep / 2 : 0);
  // The upper hull preserves the tyre's rounded shoulders and bridges gaps in the mesh.
  const hull = [];
  for (let i = 0; i <= profileBins; i++) {
    const height = Math.max(peaks[i - 1] ?? 0, peaks[i] ?? 0);
    if (!height) continue;
    const x = i * step - halfWidth;
    while (hull.length >= 2) {
      const [ax, ar] = hull[hull.length - 2], [bx, br] = hull[hull.length - 1];
      if ((br - ar) * (x - bx) > (height - br) * (bx - ax)) break;
      hull.pop();
    }
    hull.push([x, height]);
  }
  const points = [];
  const spacing = Math.max(.008, step);
  for (let i = 1; i < hull.length; i++) {
    const [ax, ar] = hull[i - 1], [bx, br] = hull[i];
    const count = Math.ceil((bx - ax) / spacing);
    for (let j = 0; j <= count; j++) {
      const x = ax + (bx - ax) * j / count;
      const outer = ar + (br - ar) * j / count + pad;
      for (let arc = 0; arc <= 60; arc++) {
        const phi = Math.PI * arc / 60;
        const z = outer * Math.cos(phi), y = outer * Math.sin(phi);
        points.push([x - pad, z, y], [x, z, y], [x + pad, z, y]);
      }
    }
  }
  return { points, reach: Math.hypot(radius + pad, halfWidth + pad) };
}
function shellCeiling(model, wheel, reach, paint, { Vector3 }) {
  // Rasterize the first upward hit around the wheel. All steering samples can
  // query the same small height field without casting against the full GLB.
  const cells = 161, step = 2 * reach / (cells - 3);
  const x0 = wheel.x - reach - step, z0 = wheel.z - reach - step;
  const bottom = wheel.y + .72 * wheel.radius;
  const heights = new Float64Array(cells * cells).fill(Infinity);
  const vertex = new Vector3();
  model.traverseVisible(mesh => {
    if (!mesh.isMesh) return;
    const { geometry, material } = mesh;
    const materials = Array.isArray(material) ? material : [material];
    const groups = Array.isArray(material) ? geometry.groups : [{ start: 0, count: Infinity, materialIndex: 0 }];
    const ranges = groups.filter(group => {
      const surface = materials[group.materialIndex];
      return surface?.visible && (!paint || surface.name.toLowerCase().startsWith(paint));
    });
    if (!ranges.length) return;
    const { position } = geometry.attributes, indices = geometry.index;
    const vertices = new Float64Array(position.count * 3);
    for (let i = 0; i < position.count; i++) {
      mesh.getVertexPosition(i, vertex).applyMatrix4(mesh.matrixWorld).toArray(vertices, i * 3);
    }
    const offset = i => 3 * (indices ? indices.getX(i) : i);
    for (const { start, count } of ranges) {
      const first = Math.max(start, geometry.drawRange.start);
      const end = Math.min(start + count, geometry.drawRange.start + geometry.drawRange.count, indices?.count ?? position.count);
      for (let i = first; i + 2 < end; i += 3) {
        const a = offset(i), b = offset(i + 1), c = offset(i + 2);
        const ax = vertices[a], ay = vertices[a + 1], az = vertices[a + 2];
        const bx = vertices[b], by = vertices[b + 1], bz = vertices[b + 2];
        const cx = vertices[c], cy = vertices[c + 1], cz = vertices[c + 2];
        if (Math.max(ay, by, cy) < bottom) continue;
        const xStart = Math.max(0, Math.ceil((Math.min(ax, bx, cx) - x0) / step));
        const xEnd = Math.min(cells - 1, Math.floor((Math.max(ax, bx, cx) - x0) / step));
        const zStart = Math.max(0, Math.ceil((Math.min(az, bz, cz) - z0) / step));
        const zEnd = Math.min(cells - 1, Math.floor((Math.max(az, bz, cz) - z0) / step));
        if (xStart > xEnd || zStart > zEnd) continue;
        const det = (bx - ax) * (cz - az) - (cx - ax) * (bz - az);
        if (Math.abs(det) < 1e-12) continue;
        for (let z = zStart; z <= zEnd; z++) {
          const dz = z0 + z * step - az;
          for (let x = xStart; x <= xEnd; x++) {
            const dx = x0 + x * step - ax;
            const u = (dx * (cz - az) - dz * (cx - ax)) / det;
            const v = ((bx - ax) * dz - (bz - az) * dx) / det;
            if (u < 0 || v < 0 || u + v > 1) continue;
            const y = ay + u * (by - ay) + v * (cy - ay);
            const cell = z * cells + x;
            if (y >= bottom && y < heights[cell]) heights[cell] = y;
          }
        }
      }
    }
  });
  return (x, z) => {
    const col = Math.round((x - x0) / step);
    const row = Math.round((z - z0) / step);
    return heights[row * cells + col] ?? Infinity;
  };
}

export function fitWheelArches(model, rigWheels, measuredWheels, geometry, tuning, paint, math) {
  model.updateWorldMatrix(true, true);
  const curves = geometry.wheels.map((wheel, i) => {
    const measured = measuredWheels[i], spin = rigWheels[i].spin;
    spin.updateWorldMatrix(true, true);
    const { points, reach } = tyreFootprint(spin, measured, math);
    const ceiling = shellCeiling(model, measured, reach, paint, math);
    const count = wheel.front ? 37 : 1;
    return Array.from({ length: count }, (_, index) => {
      const a = (index - (count - 1) / 2) * angleStep;
      const sin = Math.sin(a), cos = Math.cos(a);
      let length = 0;
      for (const [x, z, y] of points) {
        const height = ceiling(measured.x + x * cos + z * sin, measured.z - x * sin + z * cos);
        length = Math.max(length, geometry.originHeight + (wheel.y ?? 0) - height + y);
      }
      return length;
    });
  });

  return geometry.wheels.map((wheel, i) => {
    const opposite = i % 2 === 0 ? i + 1 : i - 1;
    const mate = curves[opposite], curve = curves[i], center = Math.floor(curve.length / 2);
    const fraction = wheel.front ? tuning.frontWeight : 1 - tuning.frontWeight;
    const rate = wheel.front ? tuning.frontSpring : tuning.rearSpring;
    const sag = tuning.mass * 9.81 * fraction / (rate * 2000);
    // Allow both sides of the axle their default sag plus a short bump-stop stroke.
    const offset = Math.max(0, Math.max(curve[center], mate[center]) + sag + bumperStroke - geometry.restLength);
    const archLengths = curve.map(length => Math.max(0, length - offset));
    let left = center, right = center;
    while (left > 0 && archLengths[left - 1] <= geometry.restLength) left--;
    while (right + 1 < archLengths.length && archLengths[right + 1] <= geometry.restLength) right++;
    return { ...wheel, y: (wheel.y ?? 0) - offset, archLengths,
      archSteering: [(left - center) * angleStep, (right - center) * angleStep] };
  });
}
