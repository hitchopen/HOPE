import { Translator, defaultTranslator } from "./i18n";

export type LiveVec = readonly number[];
export type LiveTelemetrySnapshot = {
  timestamp_s: number;
  session_id: string;
  generation: number;
  shot: number;
  runner_mode?: string | null;
  runner_age_ms?: number | null;
  display_pose_held?: boolean;
  display_mocap_body?: boolean;
  display_joints_reference?: boolean;
  robot_available: boolean;
  robot_age_ms: number | null;
  /** Mocap pelvis pose only; present without a Runner. */
  base_available?: boolean;
  base_age_ms?: number | null;
  play_state_age_ms: number | null;
  play_state: {
    state: string;
    reason: string;
    observation_missing: boolean;
    forwarding: boolean;
    serve_armed?: boolean;
    receive_armed?: boolean;
    local_stopped?: boolean;
    receiver_bounces?: number;
  } | null;
  robot_xyz: LiveVec | null;
  robot_rpy_deg: LiveVec | null;
  last_pose_age_s?: number;
  last_robot_xyz?: LiveVec;
  last_robot_rpy_deg?: LiveVec;
  racket_xyz: LiveVec | null;
  racket_speed: number | null;
  ball_xyz: LiveVec | null;
  target_xyz: LiveVec | null;
  target_swing_sign?: number;
  policy_swing_sign?: number;
  frozen: { generation: number; timestamp_s: number; ball_xyz: LiveVec } | null;
  policy_frozen: {
    generation: number;
    timestamp_s: number;
    racket_xyz: LiveVec;
    delta_xyz: LiveVec | null;
    sample_age_ms: number;
  } | null;
};
export function parseLiveTelemetry(raw: unknown): LiveTelemetrySnapshot | undefined {
  if (typeof raw !== "string") {
    return undefined;
  }
  try {
    const value = JSON.parse(raw) as LiveTelemetrySnapshot;
    if (
      !Number.isFinite(value.timestamp_s) ||
      typeof value.session_id !== "string" ||
      !Number.isSafeInteger(value.generation) ||
      value.generation < 0
    ) {
      return undefined;
    }
    return {
      ...value,
      frozen: value.frozen?.generation === value.generation ? value.frozen : null,
      policy_frozen:
        value.policy_frozen?.generation === value.generation ? value.policy_frozen : null,
    };
  } catch {
    return undefined;
  }
}
export function liveTelemetryFresh(
  value: LiveTelemetrySnapshot | undefined,
  receivedAt: number,
  now: number,
): boolean {
  return (
    value != undefined &&
    now >= receivedAt &&
    now - receivedAt < 1000 &&
    Math.abs(now - value.timestamp_s * 1000) < 1000
  );
}
/** Which part of the drawn robot is not live: the whole body, only the limbs, or nothing. */
export type PoseNotice = "held" | "jointsHeld" | undefined;
export function poseNotice(value: LiveTelemetrySnapshot | undefined, receivedAt: number, now: number): PoseNotice {
  if (value == undefined || !liveTelemetryFresh(value, receivedAt, now)) { return undefined; }
  return value.display_pose_held === true ? "held" : value.display_mocap_body === true ? "jointsHeld" : undefined;
}
/** A notice appears, changes and goes only once it has lasted, so a short gap in the data does not make it blink. */
export type SettledNotice = { shown: PoseNotice; next: PoseNotice; since: number };
export function settleNotice(old: SettledNotice, next: PoseNotice, at: number): SettledNotice {
  if (old.next !== next) { return { shown: old.shown, next, since: at }; }
  return old.shown !== next && at - old.since >= 900 ? { ...old, shown: next } : old;
}
export function liveSourceFresh(age: number | null | undefined): boolean {
  return typeof age === "number" && Number.isFinite(age) && age >= 0 && age < 1000;
}

/** Where the robot is. Its position needs only mocap; without it this is the last known pose, not the pose of now. */
export function robotPose(value: LiveTelemetrySnapshot | undefined): {
  live: boolean; joints: boolean; heldSeconds: number | undefined;
  xyz: LiveVec | null | undefined; rpy: LiveVec | null | undefined;
} {
  const joints = value?.robot_available === true && liveSourceFresh(value.robot_age_ms);
  const live = joints || (value?.base_available === true && liveSourceFresh(value.base_age_ms));
  if (value != undefined && live) { return { live, joints, heldSeconds: undefined, xyz: value.robot_xyz, rpy: value.robot_rpy_deg }; }
  const xyz = value?.last_robot_xyz, rpy = value?.last_robot_rpy_deg, age = value?.last_pose_age_s;
  return { live, joints, xyz, rpy,
    heldSeconds: xyz != undefined && rpy != undefined && age != undefined && Number.isFinite(age) ? Math.floor(age) : undefined };
}

export function liveRunnerLabel(value: LiveTelemetrySnapshot | undefined, t: Translator = defaultTranslator): string {
  if (!liveSourceFresh(value?.runner_age_ms) || value?.runner_mode == undefined) {
    return t("telemetry.unknown");
  }
  const names: Record<string, string> = {
    PASSIVE: t("telemetry.passive"),
    PD_STAND: t("telemetry.stand"),
    MOTION: t("telemetry.motion"),
    SERVE: t("telemetry.serve"),
    TELEOP: t("telemetry.teleop"),
    WALK_STAND: t("telemetry.walkStand"),
    DOCK: t("telemetry.dock"),
  };
  return names[value.runner_mode] ?? value.runner_mode;
}

/** The mode in one word for the live panel; the full label stays in its tooltip. */
export function liveRunnerShort(value: LiveTelemetrySnapshot | undefined, t: Translator = defaultTranslator): string {
  if (!liveSourceFresh(value?.runner_age_ms) || value?.runner_mode == undefined) {
    return t("telemetry.unknown");
  }
  const names: Record<string, string> = {
    PASSIVE: t("runnerShort.passive"),
    PD_STAND: t("runnerShort.stand"),
    MOTION: t("runnerShort.receive"),
    SERVE: t("runnerShort.serve"),
    TELEOP: t("runnerShort.teleop"),
    WALK_STAND: t("runnerShort.walkStand"),
    DOCK: t("runnerShort.dock"),
    UNKNOWN: t("telemetry.unknown"),
  };
  return names[value.runner_mode] ?? value.runner_mode;
}

export type LiveShotEvents = { target: boolean; plane: boolean; strike: boolean; deltaMm?: number };

/** Per-ball event lights for the current generation. Display only; uses the parsed snapshot. */
export function liveShotEvents(value: LiveTelemetrySnapshot | undefined): LiveShotEvents {
  const delta = value?.policy_frozen?.delta_xyz;
  const target = value?.target_xyz;
  const deltaMm = delta?.length === 3 && delta.every((v) => Number.isFinite(v))
    ? Math.hypot(delta[0] ?? 0, delta[1] ?? 0, delta[2] ?? 0) * 1000 : undefined;
  return {
    target: target?.length === 3,
    plane: value?.frozen != undefined,
    strike: value?.policy_frozen != undefined,
    deltaMm: value?.policy_frozen != undefined ? deltaMm : undefined,
  };
}
