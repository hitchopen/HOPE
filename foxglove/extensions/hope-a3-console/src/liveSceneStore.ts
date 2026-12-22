import { DrawItem, Rgb } from "./live3dRenderer";
import { Mat4, Quat, Vec3, compose, multiply } from "./live3dMath";
import { NO_SHOT, ShotTrack, TrackPoint, appendTrail, currentShot } from "./liveShotTrack";

// Latest picture of /hope/live/*. Display only; nothing here is published.
export const LIVE_SCENE_TOPICS = {
  scene: "/hope/live/scene", robot: "/hope/live/robot", target: "/hope/live/target",
  frozen: "/hope/live/frozen", tf: "/hope/live/tf",
} as const;

type Point = { x: number; y: number; z: number };
type MarkerMessage = {
  header: { frame_id: string }; ns: string; id: number; action: number;
  pose: { position: Point; orientation: Quat }; scale: Point;
  color: { r: number; g: number; b: number }; points?: readonly Point[]; mesh_resource?: string;
};
type TransformMessage = { child_frame_id: string; transform: { translation: Point; rotation: Quat } };
type Part = { url: string; frame: string; pose: Mat4; color: Rgb };

const ADD = 0, DELETE = 2, DELETE_ALL = 3;
const vec = (p: Point): Vec3 => [p.x, p.y, p.z];
const GHOST: Record<string, Rgb> = { target: [0.30, 0.62, 1.0], actual_frozen: [1.0, 0.36, 0.32] };

/** Plain black and white on screen: the scene light is bluish, so the blue share is taken back here.
 * Only a lost robot, which arrives already muted, may look blue-grey. */
export function robotTone([r, g, b]: Rgb): Rgb {
  return [0.99 * r, 0.93 * g, 0.84 * b];
}

/** Outline tubes are made for the built-in 3D panel; here they only supply the strike point. */
const outline = (key: string): boolean => key.split("/")[0]!.endsWith("_outline");

export class LiveSceneStore {
  table: Vec3 = [1.37, -0.7625, 0];
  ball: Vec3 | undefined;
  frozenBall: Vec3 | undefined;
  target: Vec3 | undefined;
  actual: Vec3 | undefined;
  shot: ShotTrack = NO_SHOT;
  /** Left and right limit (y) of the Console's local accept-range preview. Drawing only. */
  lane: readonly [number, number] | undefined;
  sceneAt = 0;
  private trail: TrackPoint[] = [];
  private robot = new Map<string, Part>();
  private ghosts = { target: new Map<string, Part>(), frozen: new Map<string, Part>() };
  private frames = new Map<string, Mat4>();

  clear(): void { Object.assign(this, new LiveSceneStore(), { lane: this.lane }); }

  apply(topic: string, message: unknown, receivedAt: number): boolean {
    if (topic === LIVE_SCENE_TOPICS.tf) {
      for (const t of (message as { transforms?: readonly TransformMessage[] }).transforms ?? []) {
        this.frames.set(t.child_frame_id, compose(vec(t.transform.translation), t.transform.rotation));
      }
      return true;
    }
    const markers = (message as { markers?: readonly MarkerMessage[] }).markers;
    if (markers == undefined) { return false; }
    if (topic === LIVE_SCENE_TOPICS.scene) { this.scene(markers); this.sceneAt = receivedAt; return true; }
    if (topic === LIVE_SCENE_TOPICS.robot) { this.parts(this.robot, markers); return true; }
    if (topic === LIVE_SCENE_TOPICS.target) {
      this.parts(this.ghosts.target, markers);
      this.target = this.origin(this.ghosts.target, "target_outline");
      return true;
    }
    if (topic === LIVE_SCENE_TOPICS.frozen) {
      this.parts(this.ghosts.frozen, markers);
      this.actual = this.origin(this.ghosts.frozen, "actual_frozen_outline");
      if (markers.some((m) => m.action === DELETE_ALL)) { this.frozenBall = undefined; }
      const ball = markers.find((m) => m.ns === "frozen_ball" && m.action === ADD);
      if (ball) { this.frozenBall = vec(ball.pose.position); }
      return true;
    }
    return false;
  }

  meshUrls(): string[] {
    const urls = new Set<string>();
    for (const parts of [this.robot, this.ghosts.target, this.ghosts.frozen]) {
      for (const [key, part] of parts) { if (!outline(key)) { urls.add(part.url); } }
    }
    return [...urls];
  }

  hasRobot(): boolean { return this.robot.size > 0; }

  items(): DrawItem[] {
    const out: DrawItem[] = [];
    const push = (part: Part, color: Rgb, alpha: number) => {
      const frame = part.frame === "world" ? undefined : this.frames.get(part.frame);
      if (part.frame !== "world" && frame == undefined) { return; }
      out.push({ mesh: part.url, model: frame ? multiply(frame, part.pose) : part.pose, color, alpha });
    };
    for (const part of this.robot.values()) { push(part, robotTone(part.color), 1); }
    for (const parts of [this.ghosts.target, this.ghosts.frozen]) {
      for (const [key, part] of parts) {
        const ns = key.slice(0, key.indexOf("/"));
        const tint = GHOST[ns];
        if (tint) { push(part, tint, 0.62); }
      }
    }
    return out;
  }

  private scene(markers: readonly MarkerMessage[]): void {
    const live = markers.filter((m) => m.action === ADD);
    const table = live.find((m) => m.ns === "table");
    if (table) { this.table = [table.pose.position.x, table.pose.position.y, table.pose.position.z + table.scale.z / 2]; }
    const ball = live.find((m) => m.ns === "ball");
    this.ball = ball ? vec(ball.pose.position) : undefined;
    const segments = live.filter((m) => m.ns === "trail").sort((a, b) => a.id - b.id).map((m) => (m.points ?? []).map(vec));
    const next = appendTrail(this.trail, segments);
    if (next !== this.trail) {
      this.trail = next;
      const shot = currentShot(next);
      // Keep showing the previous flight until a new one is clearly on its way.
      if (shot.incoming.length > 0) { this.shot = shot; }
    }
  }

  private parts(into: Map<string, Part>, markers: readonly MarkerMessage[]): void {
    for (const m of markers) {
      const key = `${m.ns}/${m.id}`;
      if (m.action === DELETE_ALL) { into.clear(); }
      else if (m.action === DELETE) { into.delete(key); }
      else if (m.mesh_resource) {
        into.set(key, { url: m.mesh_resource, frame: m.header.frame_id,
          pose: compose(vec(m.pose.position), m.pose.orientation, vec(m.scale)), color: [m.color.r, m.color.g, m.color.b] });
      }
    }
  }

  private origin(parts: Map<string, Part>, ns: string): Vec3 | undefined {
    const pose = parts.get(`${ns}/0`)?.pose;
    return pose ? [pose[12]!, pose[13]!, pose[14]!] : undefined;
  }
}
