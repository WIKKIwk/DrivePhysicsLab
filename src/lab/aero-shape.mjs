// Orthographic triangle coverage in metres. All three silhouettes use the same
// normalised car coordinates as the physics rig (nose -Z, ground Y=0).
function projection(uMin, vMin, width, height) {
  const cell = Math.max(width, height) / 72;
  const cols = Math.max(1, Math.ceil(width / cell)), rows = Math.max(1, Math.ceil(height / cell));
  return { uMin, vMin, cell, cols, rows, solid: new Uint8Array(cols * rows) };
}

function raster(mask, ax, ay, bx, by, cx, cy) {
  if (ay > by) { [ay, by] = [by, ay]; [ax, bx] = [bx, ax]; }
  if (by > cy) { [by, cy] = [cy, by]; [bx, cx] = [cx, bx]; }
  if (ay > by) { [ay, by] = [by, ay]; [ax, bx] = [bx, ax]; }
  const { uMin, vMin, cell, cols, rows, solid } = mask;
  const first = Math.max(0, Math.ceil((ay - vMin) / cell - .5));
  const end = Math.min(rows, Math.ceil((cy - vMin) / cell - .5));
  if (first >= end) return;
  for (let y = first; y < end; y++) {
    const v = vMin + (y + .5) * cell;
    const u0 = ax + (cx - ax) * (v - ay) / (cy - ay);
    const u1 = v < by ? ax + (bx - ax) * (v - ay) / (by - ay) : bx + (cx - bx) * (v - by) / (cy - by);
    const left = Math.max(0, Math.ceil((Math.min(u0, u1) - uMin) / cell - .5));
    const right = Math.min(cols, Math.ceil((Math.max(u0, u1) - uMin) / cell - .5));
    if (left < right) solid.fill(1, y * cols + left, y * cols + right);
  }
}

const area = mask => mask.cell ** 2 * mask.solid.reduce((sum, value) => sum + value, 0);

export function measureAeroShape(root, size, { Matrix4, Vector3 }) {
  const front = projection(-size.x / 2, 0, size.x, size.y);
  const side = projection(-size.z / 2, 0, size.z, size.y);
  const plan = projection(-size.z / 2, -size.x / 2, size.z, size.x);
  const point = new Vector3(), instance = new Matrix4();
  root.traverseVisible(mesh => {
    const geom = mesh.geometry;
    if (!mesh.isMesh || !geom?.attributes.position) return;
    const position = geom.attributes.position, indices = geom.index;
    const vertices = new Float32Array(3 * position.count);
    for (let copy = 0; copy < (mesh.isInstancedMesh ? mesh.count : 1); copy++) {
      if (mesh.isInstancedMesh) { mesh.getMatrixAt(copy, instance); instance.premultiply(mesh.matrixWorld); }
      else instance.copy(mesh.matrixWorld);
      for (let i = 0; i < position.count; i++) point.fromBufferAttribute(position, i).applyMatrix4(instance).toArray(vertices, i * 3);
      const end = Math.min(indices?.count ?? position.count, geom.drawRange.start + geom.drawRange.count);
      for (let i = geom.drawRange.start; i + 2 < end; i += 3) {
        const a = 3 * (indices ? indices.getX(i) : i);
        const b = 3 * (indices ? indices.getX(i + 1) : i + 1);
        const c = 3 * (indices ? indices.getX(i + 2) : i + 2);
        raster(front, vertices[a], vertices[a+1], vertices[b], vertices[b+1], vertices[c], vertices[c+1]);
        raster(side, vertices[a+2], vertices[a+1], vertices[b+2], vertices[b+1], vertices[c+2], vertices[c+1]);
        raster(plan, vertices[a+2], vertices[a], vertices[b+2], vertices[b], vertices[c+2], vertices[c]);
      }
    }
  });
  return { frontArea: area(front), sideArea: area(side), plan, side, height: size.y };
}
