// Column-major 4x4 matrices for the live 3D panel. World axes are ROS: x forward, y left, z up.
export type Vec3 = readonly [number, number, number];
export type Mat4 = Float32Array;
export type Quat = { x: number; y: number; z: number; w: number };

export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const length = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const distance = (a: Vec3, b: Vec3): number => length(sub(a, b));
export const cross = (a: Vec3, b: Vec3): Vec3 =>
  [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const normalize = (a: Vec3): Vec3 => {
  const l = length(a);
  return l > 1e-12 ? scale(a, 1 / l) : [0, 0, 0];
};

export function identity(): Mat4 {
  const m = new Float32Array(16);
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
}

export function multiply(a: Mat4, b: Mat4): Mat4 {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] = a[r]! * b[c * 4]! + a[4 + r]! * b[c * 4 + 1]! +
        a[8 + r]! * b[c * 4 + 2]! + a[12 + r]! * b[c * 4 + 3]!;
    }
  }
  return out;
}

export function compose(p: Vec3, q: Quat, s: Vec3 = [1, 1, 1]): Mat4 {
  const n = Math.hypot(q.x, q.y, q.z, q.w) || 1;
  const [x, y, z, w] = [q.x / n, q.y / n, q.z / n, q.w / n];
  const m = new Float32Array(16);
  m[0] = (1 - 2 * (y * y + z * z)) * s[0];
  m[1] = 2 * (x * y + z * w) * s[0];
  m[2] = 2 * (x * z - y * w) * s[0];
  m[4] = 2 * (x * y - z * w) * s[1];
  m[5] = (1 - 2 * (x * x + z * z)) * s[1];
  m[6] = 2 * (y * z + x * w) * s[1];
  m[8] = 2 * (x * z + y * w) * s[2];
  m[9] = 2 * (y * z - x * w) * s[2];
  m[10] = (1 - 2 * (x * x + y * y)) * s[2];
  m[12] = p[0];
  m[13] = p[1];
  m[14] = p[2];
  m[15] = 1;
  return m;
}

export function lookAt(eye: Vec3, target: Vec3, up: Vec3): Mat4 {
  const f = normalize(sub(target, eye));
  const s = normalize(cross(f, up));
  const u = cross(s, f);
  const m = identity();
  m[0] = s[0]; m[4] = s[1]; m[8] = s[2];
  m[1] = u[0]; m[5] = u[1]; m[9] = u[2];
  m[2] = -f[0]; m[6] = -f[1]; m[10] = -f[2];
  m[12] = -(s[0] * eye[0] + s[1] * eye[1] + s[2] * eye[2]);
  m[13] = -(u[0] * eye[0] + u[1] * eye[1] + u[2] * eye[2]);
  m[14] = f[0] * eye[0] + f[1] * eye[1] + f[2] * eye[2];
  return m;
}

export function perspective(fovYDeg: number, aspect: number, near: number, far: number): Mat4 {
  const f = 1 / Math.tan((fovYDeg * Math.PI) / 360);
  const m = new Float32Array(16);
  m[0] = f / aspect;
  m[5] = f;
  m[10] = (far + near) / (near - far);
  m[11] = -1;
  m[14] = (2 * far * near) / (near - far);
  return m;
}

/** Pixel position inside a viewport of w × h CSS pixels, or undefined behind the camera. */
export function project(viewProjection: Mat4, p: Vec3, w: number, h: number): readonly [number, number] | undefined {
  const m = viewProjection;
  const cw = m[3]! * p[0] + m[7]! * p[1] + m[11]! * p[2] + m[15]!;
  if (cw <= 1e-6) { return undefined; }
  const cx = (m[0]! * p[0] + m[4]! * p[1] + m[8]! * p[2] + m[12]!) / cw;
  const cy = (m[1]! * p[0] + m[5]! * p[1] + m[9]! * p[2] + m[13]!) / cw;
  return [(cx * 0.5 + 0.5) * w, (0.5 - cy * 0.5) * h];
}

export type OrbitCamera = { target: Vec3; distance: number; azimuthDeg: number; elevationDeg: number };
export const ORBIT_FOV_DEG = 34;
/** Behind the robot's right shoulder, looking over the racket along the table. */
export const SHOULDER_CAMERA: OrbitCamera = { target: [0.66, -0.66, -0.13], distance: 4.75, azimuthDeg: 226, elevationDeg: 27 };

export function orbitEye(camera: OrbitCamera): Vec3 {
  const az = (camera.azimuthDeg * Math.PI) / 180;
  const el = (camera.elevationDeg * Math.PI) / 180;
  return add(camera.target, [
    camera.distance * Math.cos(el) * Math.cos(az),
    camera.distance * Math.cos(el) * Math.sin(az),
    camera.distance * Math.sin(el),
  ]);
}

export function validOrbitCamera(value: unknown): OrbitCamera | undefined {
  const c = value as Partial<OrbitCamera> | undefined;
  const t = c?.target;
  return Array.isArray(t) && t.length === 3 && t.every((v) => Number.isFinite(v) && Math.abs(v) < 20) &&
    Number.isFinite(c?.distance) && c!.distance! >= 0.5 && c!.distance! <= 20 &&
    Number.isFinite(c?.azimuthDeg) && Number.isFinite(c?.elevationDeg) && Math.abs(c!.elevationDeg!) < 90
    ? (c as OrbitCamera) : undefined;
}
