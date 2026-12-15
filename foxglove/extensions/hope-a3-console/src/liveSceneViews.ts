import { parseBallYBounds } from "./ballYFilter";
import { DotItem, LineItem, Rgb, ViewFrame } from "./live3dRenderer";
import { LiveSceneStore } from "./liveSceneStore";
import { Mat4, ORBIT_FOV_DEG, OrbitCamera, Vec3, lookAt, multiply, orbitEye, perspective } from "./live3dMath";
import { TABLE_LENGTH_M, trackDots } from "./liveShotTrack";

export type Size = { width: number; height: number };
export type ViewCamera = { viewProjection: Mat4; eye: Vec3 };

const ORANGE: Rgb = [1.0, 0.70, 0.27];
const CREAM: Rgb = [1.0, 0.90, 0.70];
const RETURN: Rgb = [0.62, 0.70, 0.80];
const RED: Rgb = [1.0, 0.45, 0.42];
const LANE: Rgb = [1.0, 0.65, 0.12];
const FULL_ASPECT = 1.6;

export function viewCamera(size: Size, orbit: OrbitCamera): ViewCamera {
  const eye = orbitEye(orbit);
  // A narrow panel keeps the same width of scene instead of cropping the table.
  const aspect = size.width / size.height;
  const fov = (Math.atan(Math.tan((ORBIT_FOV_DEG * Math.PI) / 360) * Math.max(1, FULL_ASPECT / aspect)) * 360) / Math.PI;
  return { eye, viewProjection: multiply(perspective(fov, aspect, 0.1, 60), lookAt(eye, orbit.target, [0, 0, 1])) };
}

/** The Console's local accept-range draft as two table lines; off when disabled, invalid or in Kernel mode. */
export function previewLane(preview: unknown): readonly [number, number] | undefined {
  const draft = preview as { enabled?: unknown; min?: unknown; max?: unknown; kernelMode?: unknown } | undefined;
  if (draft?.enabled !== true || draft.kernelMode !== false ||
      typeof draft.min !== "string" || typeof draft.max !== "string") { return undefined; }
  const bounds = parseBallYBounds(draft.min, draft.max);
  return bounds ? [bounds.max, bounds.min] : undefined;
}

export function viewFrame(camera: ViewCamera, size: Size, ratio: number, store: LiveSceneStore): ViewFrame {
  const lines: LineItem[] = [];
  const dots: DotItem[] = [];
  const line = (points: readonly Vec3[], color: Rgb, alpha: number, widthPx: number) => {
    lines.push({ points, color, alpha, widthPx: widthPx * ratio });
  };
  const dot = (at: Vec3 | undefined, color: Rgb, sizePx: number, style: DotItem["style"], alpha = 1) => {
    if (at) { dots.push({ at, color, alpha, sizePx: sizePx * ratio, style }); }
  };
  for (const y of store.lane ?? []) {
    const [x, , z] = store.table;
    line([[x - TABLE_LENGTH_M / 2, y, z + 0.012], [x + TABLE_LENGTH_M / 2, y, z + 0.012]], LANE, 0.95, 2.6);
  }
  for (const run of store.shot.outgoingCurves) { line(run, RETURN, 0.55, 1.6); }
  for (const run of store.shot.incomingCurves) {
    line(run, ORANGE, 0.16, 9);
    line(run, ORANGE, 1, 2.6);
  }
  for (const at of trackDots(store.shot.incomingCurves)) { dot(at, CREAM, 6.5, "dot"); }
  for (const at of store.shot.bounces) { dot([at[0], at[1], at[2] + 0.004], ORANGE, 17, "ring"); }
  dot(store.frozenBall, ORANGE, 12, "dot");
  dot(store.actual, RED, 12, "dot");
  dot(store.ball, ORANGE, 34, "ball");
  return {
    width: Math.round(size.width * ratio), height: Math.round(size.height * ratio),
    viewProjection: camera.viewProjection, eye: camera.eye, table: store.table,
    items: store.items(), lines, dots,
  };
}
