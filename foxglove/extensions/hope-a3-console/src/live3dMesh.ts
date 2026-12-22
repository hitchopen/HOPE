// Robot meshes arrive as full CAD STL (840k triangles in total). They are welded and thinned once when
// loaded, so drawing stays cheap, and get smooth normals so shells do not look faceted.
export type MeshData = { positions: Float32Array; normals: Float32Array; triangles: number };

export function parseBinaryStl(buffer: ArrayBuffer): Float32Array {
  if (buffer.byteLength < 84) { throw new Error("stl_short"); }
  const view = new DataView(buffer);
  const count = view.getUint32(80, true);
  if (84 + count * 50 > buffer.byteLength) { throw new Error("stl_size"); }
  const out = new Float32Array(count * 9);
  for (let i = 0, o = 0; i < count; i++) {
    let at = 84 + i * 50 + 12;
    for (let k = 0; k < 9; k++, at += 4) { out[o++] = view.getFloat32(at, true); }
  }
  return out;
}

/** Grid size that keeps small parts crisp and dense CAD parts light. */
export function clusterCell(soup: Float32Array): number {
  let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
  for (let i = 0; i < soup.length; i += 3) {
    const x = soup[i]!, y = soup[i + 1]!, z = soup[i + 2]!;
    if (x < x0) { x0 = x; }
    if (x > x1) { x1 = x; }
    if (y < y0) { y0 = y; }
    if (y > y1) { y1 = y; }
    if (z < z0) { z0 = z; }
    if (z > z1) { z1 = z; }
  }
  const diagonal = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
  const triangles = soup.length / 9;
  return Math.min(0.006, Math.max(0.0004, (diagonal / 150) * Math.min(1.6, Math.sqrt(triangles / 9000))));
}

const SLICE = 6000;

/** The thinning in short steps, so the caller can let Foxglove draw in between. */
export function* simplifySteps(soup: Float32Array, cell: number, creaseCos = 0.62): Generator<undefined, MeshData> {
  const corners = soup.length / 3;
  const clusters = new Map<number, number>();
  const corner = new Uint32Array(corners);
  let sums: number[] = [];
  const counts: number[] = [];
  for (let i = 0; i < corners; i++) {
    if (i % (SLICE * 3) === 0) { yield; }
    const x = soup[i * 3]!, y = soup[i * 3 + 1]!, z = soup[i * 3 + 2]!;
    // 17 bits per axis around zero: exact in a double, and far faster than string keys.
    const key = (Math.round(x / cell) + 65536) + (Math.round(y / cell) + 65536) * 131072 +
      (Math.round(z / cell) + 65536) * 17179869184;
    let id = clusters.get(key);
    if (id == undefined) {
      id = counts.length;
      clusters.set(key, id);
      sums.push(0, 0, 0);
      counts.push(0);
    }
    corner[i] = id;
    sums[id * 3]! += x;
    sums[id * 3 + 1]! += y;
    sums[id * 3 + 2]! += z;
    counts[id]!++;
  }
  const vertex = new Float32Array(sums.length);
  for (let i = 0; i < vertex.length; i++) { vertex[i] = sums[i]! / counts[(i / 3) | 0]!; }
  sums = [];
  const faces: number[] = [];
  const faceNormals: number[] = [];
  const seen = new Set<number>();
  const base = counts.length;
  for (let f = 0; f < corners; f += 3) {
    if (f % (SLICE * 3) === 0) { yield; }
    const a = corner[f]!, b = corner[f + 1]!, c = corner[f + 2]!;
    if (a === b || b === c || a === c) { continue; }
    // Keep one copy per winding, rotated to a canonical first index.
    const key = a < b && a < c ? (a * base + b) * base + c : b < c ? (b * base + c) * base + a : (c * base + a) * base + b;
    if (seen.has(key)) { continue; }
    seen.add(key);
    const ux = vertex[b * 3]! - vertex[a * 3]!, uy = vertex[b * 3 + 1]! - vertex[a * 3 + 1]!, uz = vertex[b * 3 + 2]! - vertex[a * 3 + 2]!;
    const vx = vertex[c * 3]! - vertex[a * 3]!, vy = vertex[c * 3 + 1]! - vertex[a * 3 + 1]!, vz = vertex[c * 3 + 2]! - vertex[a * 3 + 2]!;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    if (nx * nx + ny * ny + nz * nz < 1e-24) { continue; }
    faces.push(a, b, c);
    faceNormals.push(nx, ny, nz); // Length = 2 × area: the weight of this face below.
  }
  yield;
  const n = faces.length / 3;
  const start = new Uint32Array(counts.length + 1);
  for (const v of faces) { start[v + 1]!++; }
  for (let i = 0; i < counts.length; i++) { start[i + 1]! += start[i]!; }
  const fill = start.slice();
  const around = new Uint32Array(faces.length);
  for (let i = 0; i < faces.length; i++) { around[fill[faces[i]!]!++] = (i / 3) | 0; }
  const positions = new Float32Array(n * 9);
  const normals = new Float32Array(n * 9);
  for (let f = 0; f < n; f++) {
    if (f % SLICE === 0) { yield; }
    const fx = faceNormals[f * 3]!, fy = faceNormals[f * 3 + 1]!, fz = faceNormals[f * 3 + 2]!;
    const fl = Math.hypot(fx, fy, fz);
    for (let k = 0; k < 3; k++) {
      const v = faces[f * 3 + k]!;
      let x = 0, y = 0, z = 0;
      for (let j = start[v]!; j < start[v + 1]!; j++) {
        const g = around[j]!;
        const gx = faceNormals[g * 3]!, gy = faceNormals[g * 3 + 1]!, gz = faceNormals[g * 3 + 2]!;
        if (gx * fx + gy * fy + gz * fz >= creaseCos * fl * Math.hypot(gx, gy, gz)) { x += gx; y += gy; z += gz; }
      }
      const l = Math.hypot(x, y, z) || 1;
      const o = f * 9 + k * 3;
      positions.set(vertex.subarray(v * 3, v * 3 + 3), o);
      normals[o] = x / l;
      normals[o + 1] = y / l;
      normals[o + 2] = z / l;
    }
  }
  return { positions, normals, triangles: n };
}

export function simplifyMesh(soup: Float32Array, cell: number): MeshData {
  const steps = simplifySteps(soup, cell);
  for (;;) { const step = steps.next(); if (step.done === true) { return step.value; } }
}

/** Axis-aligned box as triangles, for the table and its frame. */
export function boxMesh(center: readonly number[], size: readonly number[]): { positions: number[]; normals: number[] } {
  const positions: number[] = [];
  const normals: number[] = [];
  for (let axis = 0; axis < 3; axis++) {
    for (const sign of [-1, 1]) {
      const u = (axis + 1) % 3, v = (axis + 2) % 3;
      const at = (su: number, sv: number): number[] => {
        const p = [0, 0, 0];
        p[axis] = center[axis]! + (sign * size[axis]!) / 2;
        p[u] = center[u]! + (su * size[u]!) / 2;
        p[v] = center[v]! + (sv * size[v]!) / 2;
        return p;
      };
      const quad = sign > 0 ? [at(-1, -1), at(1, -1), at(1, 1), at(-1, 1)] : [at(-1, -1), at(-1, 1), at(1, 1), at(1, -1)];
      for (const i of [0, 1, 2, 0, 2, 3]) {
        positions.push(...quad[i]!);
        const normal = [0, 0, 0];
        normal[axis] = sign;
        normals.push(...normal);
      }
    }
  }
  return { positions, normals };
}
