import { Vec3, distance } from "./live3dMath";

/** One measured ball position; `gap` = the ball was not seen between the previous point and this one. */
export type TrackPoint = { p: Vec3; gap: boolean };
export type ShotTrack = {
  /** Last flight towards the robot (x decreasing), start to end. */
  incoming: TrackPoint[];
  /** What the ball did after that flight turned around. */
  outgoing: TrackPoint[];
  /** Measured table contacts of the incoming flight. */
  bounces: Vec3[];
  /** Drawing curves of both flights: one per seen stretch, cut where the ball touched the table. */
  incomingCurves: Vec3[][];
  outgoingCurves: Vec3[][];
};
export const NO_SHOT: ShotTrack = { incoming: [], outgoing: [], bounces: [], incomingCurves: [], outgoingCurves: [] };

export const TABLE_LENGTH_M = 2.74;
export const TABLE_WIDTH_M = 1.525;
const TURN_M = 0.06;
const JUMP_M = 0.5;
const MIN_INCOMING_M = 0.4;
const MIN_OUTGOING_M = 0.2;
const MAX_POINTS = 2500;
const SMOOTH_REACH = 7;
const SMOOTH_PASSES = 2;

/**
 * The scene topic repeats a sliding 1.8 s window of measured points. Append only what is new, so a finished
 * flight stays visible until the next ball instead of eroding from its tail.
 */
export function appendTrail(buffer: TrackPoint[], segments: readonly (readonly Vec3[])[]): TrackPoint[] {
  const window: TrackPoint[] = [];
  for (const segment of segments) {
    segment.forEach((p, i) => { window.push({ p, gap: i === 0 && window.length > 0 }); });
  }
  if (window.length === 0) { return buffer; }
  const last = buffer[buffer.length - 1]?.p;
  if (last == undefined) { return window; }
  for (let i = window.length - 1; i >= 0; i--) {
    const p = window[i]!.p;
    if (p[0] === last[0] && p[1] === last[1] && p[2] === last[2]) {
      return i === window.length - 1 ? buffer : [...buffer, ...window.slice(i + 1)].slice(-MAX_POINTS);
    }
  }
  // Nothing in common: the window moved past the old points (long occlusion or a new session).
  return [...buffer, { ...window[0]!, gap: true }, ...window.slice(1)].slice(-MAX_POINTS);
}

type Leg = { direction: number; start: number; end: number };

function legs(points: readonly TrackPoint[]): Leg[] {
  const out: Leg[] = [];
  let start = 0, extreme = 0, direction = 0;
  const close = (end: number) => { if (direction !== 0 && end > start) { out.push({ direction, start, end }); } };
  for (let i = 1; i < points.length; i++) {
    const x = points[i]!.p[0];
    if (points[i]!.gap && distance(points[i]!.p, points[i - 1]!.p) > JUMP_M) {
      close(extreme);
      start = extreme = i;
      direction = 0;
      continue;
    }
    if (direction === 0) {
      const moved = x - points[start]!.p[0];
      if (Math.abs(moved) > TURN_M) { direction = Math.sign(moved); extreme = i; }
    } else if ((x - points[extreme]!.p[0]) * direction >= 0) {
      extreme = i;
    } else if ((points[extreme]!.p[0] - x) * direction > TURN_M) {
      close(extreme);
      start = extreme;
      direction = -direction;
      extreme = i;
    }
  }
  close(points.length - 1);
  return out;
}

const span = (points: readonly TrackPoint[], leg: Leg): number =>
  Math.abs(points[leg.end]!.p[0] - points[leg.start]!.p[0]);

/** Index of every measured table contact. */
function tableContacts(points: readonly TrackPoint[]): number[] {
  const out: number[] = [];
  for (let i = 1; i < points.length - 1; i++) {
    const { p } = points[i]!;
    if (p[2] > 0.075 || p[2] < -0.03 || p[0] < -0.02 || p[0] > TABLE_LENGTH_M + 0.02 ||
        p[1] > 0.02 || p[1] < -TABLE_WIDTH_M - 0.02) { continue; }
    // A contact is a sharp low point: the ball was clearly higher shortly before and after.
    let before = p[2], after = p[2], lowest = true;
    for (let k = i - 1; k >= Math.max(0, i - 12) && !points[k + 1]!.gap; k--) {
      before = Math.max(before, points[k]!.p[2]);
      if (i - k <= 3 && points[k]!.p[2] < p[2]) { lowest = false; }
    }
    for (let k = i + 1; k <= Math.min(points.length - 1, i + 12) && !points[k]!.gap; k++) {
      after = Math.max(after, points[k]!.p[2]);
      if (k - i <= 3 && points[k]!.p[2] <= p[2]) { lowest = false; }
    }
    if (lowest && before - p[2] > 0.012 && after - p[2] > 0.012 &&
        (out.length === 0 || distance(points[out[out.length - 1]!]!.p, p) > 0.15)) {
      out.push(i);
    }
  }
  return out;
}

/**
 * Mocap jitters by a few millimetres at 200 Hz, which draws as a wobbly rope. A short centred mean (±35 ms)
 * removes it. Ends stay exactly where measured, so corners at bounces and the link to the ball are kept.
 */
export function smoothCurve(points: readonly Vec3[]): Vec3[] {
  let from = points.slice();
  for (let pass = 0; pass < SMOOTH_PASSES; pass++) {
    from = from.map((_, i) => {
      const reach = Math.min(SMOOTH_REACH, i, from.length - 1 - i);
      const sum = [0, 0, 0];
      for (let k = i - reach; k <= i + reach; k++) {
        for (let axis = 0; axis < 3; axis++) { sum[axis]! += from[k]![axis]!; }
      }
      const n = 2 * reach + 1;
      return [sum[0]! / n, sum[1]! / n, sum[2]! / n] as const;
    });
  }
  return from;
}

/** Split at gaps and contacts: an unseen stretch is left open, never drawn as if measured. */
export function trackCurves(points: readonly TrackPoint[], contacts: readonly number[] = []): Vec3[][] {
  const runs: Vec3[][] = [];
  points.forEach(({ p, gap }, i) => {
    if (i === 0 || gap) { runs.push([p]); return; }
    runs[runs.length - 1]!.push(p);
    if (contacts.includes(i)) { runs.push([p]); }
  });
  return runs.filter((run) => run.length > 1).map(smoothCurve);
}

export function currentShot(points: readonly TrackPoint[]): ShotTrack {
  const all = legs(points);
  for (let i = all.length - 1; i >= 0; i--) {
    const leg = all[i]!;
    if (leg.direction < 0 && span(points, leg) >= MIN_INCOMING_M) {
      const incoming = points.slice(leg.start, leg.end + 1);
      const next = all[i + 1];
      const outgoing = next != undefined && next.start === leg.end && span(points, next) >= MIN_OUTGOING_M
        ? points.slice(next.start, next.end + 1) : [];
      const contacts = tableContacts(incoming);
      return {
        incoming, outgoing,
        bounces: contacts.map((at) => [incoming[at]!.p[0], incoming[at]!.p[1], 0] as const),
        incomingCurves: trackCurves(incoming, contacts),
        outgoingCurves: trackCurves(outgoing, tableContacts(outgoing)),
      };
    }
  }
  return NO_SHOT;
}

/** Evenly spaced dots along the drawn curves; never placed inside a gap. */
export function trackDots(curves: readonly (readonly Vec3[])[], spacing = 0.2): Vec3[] {
  const out: Vec3[] = [];
  let travelled = 0;
  for (const curve of curves) {
    for (let i = 1; i < curve.length; i++) {
      travelled += distance(curve[i]!, curve[i - 1]!);
      if (travelled >= spacing) { out.push(curve[i]!); travelled = 0; }
    }
  }
  return out;
}
